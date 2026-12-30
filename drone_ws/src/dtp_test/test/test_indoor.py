"""Indoor (Phase 3) scenarios, judging, safety-monitor geometry and the pre-flight checklist."""

import pytest

from dtp_test.campaign import jobs
from dtp_test.indoor import GATE_M, INDOOR_TESTS, ROOM, generate_indoor_scenario, judge
from dtp_test.mocap_bridge import enu_flu_to_ned_frd, matrix_to_quat, quat_to_matrix
from dtp_test.preflight import evaluate, health_names
from dtp_test.safety_monitor import fence_violation, stop_point
from dtp_test.worldgen import ScenarioSpec, min_obstacle_distance


@pytest.mark.parametrize("test", INDOOR_TESTS)
def test_indoor_scenarios_are_valid(test):
    for layout in range(6):
        s = generate_indoor_scenario(layout, test)
        assert s.environment == "indoor" and s.success_radius_m == GATE_M and s.cruise_alt_m < 4
        assert ROOM[0] < s.target.x < ROOM[1] and ROOM[2] < s.target.y < ROOM[3]
        assert min_obstacle_distance(s, (s.target.x, s.target.y, 1.0))[0] > 0.6  # pad in an aisle
        assert min_obstacle_distance(s, (0.0, 0.0, 1.0))[0] > 2.0  # clear take-off
        assert ScenarioSpec.from_dict(s.to_dict()) == s
        x0, x1 = s.geofence[0], s.geofence[1]
        assert (s.target.x > x1) == (test == "geofence")


def test_judge_rules():
    s = generate_indoor_scenario(0, "landing")
    assert judge(s, {"score": {"outcome": "success", "landing_error_m": 0.03}})["passed"]
    assert not judge(s, {"score": {"outcome": "poor_landing", "landing_error_m": 0.08}})["passed"]
    g = generate_indoor_scenario(0, "geofence")
    assert judge(g, {"score": {"outcome": "poor_landing"}, "max_fence_violation_m": 0.1})["passed"]
    assert not judge(g, {"score": {"outcome": "poor_landing"}, "max_fence_violation_m": 0.9})["passed"]
    k = generate_indoor_scenario(0, "kill_switch")
    assert judge(k, {"score": {}, "kill_latency_s": 0.05})["passed"]
    assert not judge(k, {"score": {}})["passed"]
    m = generate_indoor_scenario(0, "marker_loss_long")
    assert judge(m, {"score": {"outcome": "poor_landing"}, "mission": {"mission_ok": False}})["passed"]
    assert not judge(m, {"score": {"outcome": "collision"}, "mission": {"mission_ok": False}})["passed"]


def test_indoor_campaign_matrix():
    j = jobs(3, 10, ["v1", "v3"], 1, "indoor")
    assert len(j) == 3 * len(INDOOR_TESTS) * 2


def test_stop_point_and_fence():
    fence = [-5.0, 5.0, -5.0, 10.0, 4.0]
    assert fence_violation([0, 0, -1], fence) == 0.0
    assert fence_violation([0, 11.0, -1], fence) == pytest.approx(1.0)
    assert fence_violation([0, 0, -5.0], fence) == pytest.approx(1.0)
    p = stop_point([0, 8.0, -2], [0, 3.0, 0])
    assert p[1] > 8.0 + 3.0 * 0.5 and fence_violation(p, fence) > 0  # 3 m/s, 2 m from fence: trips
    assert stop_point([1, 2, -3], [0, 0, 0]) == [1, 2, -3]


def test_mocap_frame_conversion():
    # vehicle at ENU (1, 2, 3) facing east (yaw 0 in ENU) -> NED (2, 1, -3), heading 90 deg (east)
    p, q = enu_flu_to_ned_frd((1, 2, 3), (1, 0, 0, 0))
    assert p.tolist() == [2, 1, -3]
    r = quat_to_matrix(*q)
    assert r[:, 0] == pytest.approx([0, 1, 0], abs=1e-9)  # body forward points east in NED
    assert r[:, 2] == pytest.approx([0, 0, 1], abs=1e-9)  # body down points down
    assert matrix_to_quat(quat_to_matrix(*q)) == pytest.approx(q)


def test_preflight_evaluate():
    good = {"duration_s": 5.0, "status": {"pre_flight_checks_pass": True, "armed": False},
            "local_position": {"xy_valid": True, "z_valid": True}, "landed": True, "battery": 0.9,
            "camera_msgs": 60, "camera_info": True, "detector_publishers": 1, "mocap_msgs": 250,
            "safety_state": "ok"}
    assert all(i.passed for i in evaluate(good, True, True))
    bad = dict(good, mocap_msgs=50, safety_state=None, battery=0.3)
    failed = {i.name for i in evaluate(bad, True, True) if not i.passed}
    assert failed == {"mocap / external vision", "safety monitor (geofence + kill switch)", "battery"}
    hold = dict(good, status={"pre_flight_checks_pass": False, "armed": False})
    assert not all(i.passed for i in evaluate(hold, True, True))
    assert all(i.passed for i in evaluate(hold, True, True, require_px4_checks=False))
    assert health_names((1 << 20) | (1 << 24)) == ["system", "global_position_estimate"]
