"""Closed-loop tests of the mission state machine against a toy point-mass vehicle."""

import math

import numpy as np
import pytest

from dtp_landing.mission import Mission, MissionConfig, State, spiral_waypoints


def fly(mission, marker_neds, *, gps_err=(0.0, 0.0), noise=0.05, seen_prob=1.0,
        hfov=1.74, dt=0.1, t_max=400.0, seed=0, decoys=()):
    rng = np.random.default_rng(seed)
    pos = np.zeros(3)
    landing = False
    t = 0.0
    while t < t_max:
        on_ground = landing and pos[2] >= -0.01
        cmd = mission.step(t, pos, landed=on_ground)
        if cmd.kind in ("done", "failsafe"):
            return cmd, pos
        if cmd.kind == "land":
            landing = True
        if landing:
            pos[2] = min(0.0, pos[2] + 0.7 * dt)
        elif cmd.position_ned is not None:
            delta = cmd.position_ned - pos
            step = min(np.linalg.norm(delta), 4.0 * dt)
            if step > 1e-9:
                pos = pos + delta / np.linalg.norm(delta) * step
        height = -pos[2]
        for m in list(marker_neds) + list(decoys):
            if height > 0.3 and np.linalg.norm(m[:2] - pos[:2]) < height * math.tan(hfov / 2) * 0.8:
                if rng.random() < seen_prob:
                    mission.add_detection(t, m + rng.normal(0, noise, 3) * max(height, 1) / 5)
        t += dt
    return None, pos


def make(target=(20.0, 10.0), **kw):
    return Mission(MissionConfig(target_ned=target, **kw))


def test_spiral_grows_and_stays_bounded():
    pts = spiral_waypoints((5, 5), 2.0, 6.0, -8.0)
    radii = [math.hypot(p[0] - 5, p[1] - 5) for p in pts]
    assert radii[0] == 0 and max(radii) <= 6.0 + 1e-9
    assert all(p[2] == -8.0 for p in pts)


def test_lands_on_marker_with_exact_gps():
    m = make()
    cmd, pos = fly(m, [np.array([20.0, 10.0, 0.0])])
    assert cmd.kind == "done", m.log
    assert np.linalg.norm(pos[:2] - [20, 10]) < 0.3


def test_finds_marker_with_gps_error_via_spiral():
    m = make(target=(23.0, 13.0))  # 4.2 m off
    cmd, pos = fly(m, [np.array([20.0, 10.0, 0.0])])
    assert cmd.kind == "done", m.log
    assert np.linalg.norm(pos[:2] - [20, 10]) < 0.3
    assert any("validation" in e for _, e in m.log)


def test_prefers_candidate_nearest_gps_estimate():
    m = make(target=(20.5, 10.0))
    cmd, pos = fly(m, [np.array([20.0, 10.0, 0.0])], decoys=[np.array([24.0, 12.0, 0.0])])
    assert cmd.kind == "done"
    assert np.linalg.norm(pos[:2] - [20, 10]) < 0.3


def test_failsafe_when_no_marker():
    m = make(search_timeout_s=30.0)
    cmd, _ = fly(m, [])
    assert cmd.kind == "failsafe"
    assert m.state == State.FAILSAFE and "search timeout" in m.failure_reason


def test_obstacle_aware_planner_is_used_during_transit():
    calls = []

    def planner(start, goal):
        calls.append((start, goal))
        if start[1] < 9.0:  # detour east first, as if a wall blocked the diagonal
            return [np.array([start[0], 10.0, goal[2]]), goal]
        return [goal]

    m = Mission(MissionConfig(target_ned=(20.0, 10.0)), planner=planner)
    cmd, _ = fly(m, [np.array([20.0, 10.0, 0.0])])
    assert cmd.kind == "done" and calls


def test_landed_ground_offset():
    m = make(ground_d=-2.0)  # landing pad on a 2 m roof
    cmd, pos = fly(m, [np.array([20.0, 10.0, -2.0])])
    # toy vehicle lands at d=0, but the land command must be issued
    assert cmd.kind in ("done",) or m.state == State.FINAL


@pytest.mark.parametrize("seed", range(5))
def test_robust_to_dropped_detections(seed):
    m = make(target=(21.0, 9.0))
    cmd, pos = fly(m, [np.array([20.0, 10.0, 0.0])], seen_prob=0.4, seed=seed)
    assert cmd.kind == "done", m.log


def test_stuck_recovery_climbs_over():
    def planner(start, goal):
        # "No path" (hold) until the vehicle is above 12 m, e.g. a wall it can only overfly.
        return [goal] if -start[2] > 12.0 else [start.copy()]

    m = Mission(MissionConfig(target_ned=(20.0, 10.0)), planner=planner)
    cmd, pos = fly(m, [np.array([20.0, 10.0, 0.0])])
    assert cmd.kind == "done", m.log
    assert any("stuck" in e for _, e in m.log)


def test_precland_handover_skips_own_descent():
    m = make(precland_handover=True)
    pos = np.zeros(3)
    kinds = set()
    t = 0.0
    marker = np.array([20.0, 10.0, 0.0])
    while t < 200 and m.state != State.FINAL:
        cmd = m.step(t, pos)
        kinds.add(cmd.kind)
        if cmd.position_ned is not None:
            d = cmd.position_ned - pos
            n = np.linalg.norm(d)
            if n > 1e-9:
                pos = pos + d / n * min(n, 0.4)
        if -pos[2] > 0.3 and np.linalg.norm(marker[:2] - pos[:2]) < -pos[2]:
            m.add_detection(t, marker)
        t += 0.1
    assert m.state == State.FINAL and State.DESCENT.value not in [e for _, e in m.log]
    cmd = m.step(t, pos)
    assert cmd.kind == "precland" and np.allclose(cmd.position_ned[:2], [20, 10], atol=0.3)
    assert m.step(t + 1, np.array([20.0, 10.0, 0.0]), landed=True).kind == "done"
