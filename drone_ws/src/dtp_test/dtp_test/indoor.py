"""Indoor (Phase 3) scenarios: a warehouse with racks, no GPS, motion capture.

The paper's indoor stage flies the real vehicle in a lab or warehouse with a
motion-capture system, a geofence and a safety pilot, before going outdoors.
This module generates the simulated equivalent and defines its test cases:

  landing            land on the marker; pass = within the 5 cm gate
  marker_loss_short  the down camera goes dark for 3 s during descent; pass =
                     the vehicle recovers and still lands within 5 cm
  marker_loss_long   dark for 12 s from the start of the search; pass = it
                     waits, then lands within 5 cm once the marker reappears,
                     or aborts safely (no collision, no landing off the gate)
  geofence           the landing site lies outside the geofence; pass = the
                     safety monitor stops the vehicle within 0.3 m of the fence
  kill_switch        the kill switch is thrown in flight; pass = motors off
                     within 0.5 s

Run with ``run_scenario --indoor <layout> --test <case>`` or ``campaign run --indoor``.
"""

from __future__ import annotations

import math
from typing import List

import numpy as np

from dtp_test.worldgen import Obstacle, Pad, ScenarioSpec, Weather

INDOOR_TESTS = ["landing", "marker_loss_short", "marker_loss_long", "geofence", "kill_switch"]
ROOM = (-4.0, 22.0, -9.0, 9.0)  # x_min, x_max, y_min, y_max (ENU, m); take-off at the origin
ROOM_HEIGHT = 6.0
GATE_M = 0.05  # indoor landing accuracy gate
FENCE_MARGIN_M = 1.0


def _walls() -> List[Obstacle]:
    x0, x1, y0, y1 = ROOM
    t = 0.3
    return [
        Obstacle("box", (x0 + x1) / 2, y0 - t / 2, 0.0, x1 - x0 + 2 * t, t, ROOM_HEIGHT, "wall"),
        Obstacle("box", (x0 + x1) / 2, y1 + t / 2, 0.0, x1 - x0 + 2 * t, t, ROOM_HEIGHT, "wall"),
        Obstacle("box", x0 - t / 2, (y0 + y1) / 2, 0.0, t, y1 - y0, ROOM_HEIGHT, "wall"),
        Obstacle("box", x1 + t / 2, (y0 + y1) / 2, 0.0, t, y1 - y0, ROOM_HEIGHT, "wall"),
    ]


def generate_indoor_scenario(layout_id: int, test: str = "landing", base_seed: int = 3100) -> ScenarioSpec:
    """Racks in rows along x with 3 m aisles; the pad sits in an aisle 9-16 m from take-off."""
    if test not in INDOOR_TESTS:
        raise ValueError(f"unknown indoor test {test!r}; expected one of {INDOOR_TESTS}")
    rng = np.random.default_rng([base_seed, layout_id])
    obstacles = _walls()
    # Rack rows at y = -6, -2, 2, 6 (+ jitter), 1 m deep, segments 4-6 m long, 3-4 m tall,
    # starting beyond x = 5 so the take-off area stays clear.
    aisles = []
    rows = [-6.0, -2.0, 2.0, 6.0]
    for i, y in enumerate(rows):
        y += float(rng.uniform(-0.3, 0.3))
        x = float(rng.uniform(5.0, 7.0))
        while x < ROOM[1] - 3.0:
            length = float(rng.uniform(4.0, 6.0))
            if x + length > ROOM[1] - 2.0:
                break
            if rng.random() < 0.85:  # occasional gap (cross aisle)
                obstacles.append(Obstacle("box", x + length / 2, y, 0.0, length, 1.0,
                                          float(rng.uniform(3.0, 4.0)), "corridor"))
            x += length + float(rng.uniform(0.0, 1.5))
        if i < len(rows) - 1:
            aisles.append((y + rows[i + 1]) / 2)
    # A few loose items (pallets, columns) in the open area.
    for _ in range(int(rng.integers(1, 4))):
        for _try in range(30):
            x, y = float(rng.uniform(2.0, 5.0)), float(rng.uniform(-7.0, 7.0))
            if math.hypot(x, y) > 3.0:
                obstacles.append(Obstacle("cylinder", x, y, 0.0, 0.4, 0.4, ROOM_HEIGHT, "scatter"))
                break
    aisle_y = float(rng.choice(aisles)) + float(rng.uniform(-0.2, 0.2))
    tx = float(rng.uniform(9.0, 16.0))
    if test == "geofence":
        tx = float(rng.uniform(15.0, 18.0))
    target = Pad(tx, aisle_y, int(rng.integers(0, 50)), 0.5, float(rng.uniform(0, 2 * math.pi)))
    # Known site from the facility map, small survey error (no GPS indoors).
    est = (tx + float(rng.normal(0, 0.15)), aisle_y + float(rng.normal(0, 0.15)))
    decoys = []
    if rng.random() < 0.5:  # a look-alike pad one aisle over
        other = [a for a in aisles if abs(a - aisle_y) > 1.0]
        decoys.append(Pad(tx + float(rng.uniform(-2, 2)), float(rng.choice(other)),
                          int(rng.integers(0, 50)), 0.5, 0.0, True))
    x0, x1, y0, y1 = ROOM
    fence = [x0 + FENCE_MARGIN_M, x1 - FENCE_MARGIN_M, y0 + FENCE_MARGIN_M, y1 - FENCE_MARGIN_M,
             ROOM_HEIGHT - 1.5]
    if test == "geofence":
        fence[1] = tx - 3.0  # the site is beyond the fence
    weather = Weather(False, 0.0, 0.0, 0.0, 70.0, 0.0, 0.15, 0.35, 0.01)
    return ScenarioSpec(f"in{layout_id:02d}_{test}", layout_id, INDOOR_TESTS.index(test), target, est,
                        decoys, obstacles, weather, cruise_alt_m=2.5, environment="indoor",
                        search_alt_m=2.5, success_radius_m=GATE_M, test=test, geofence=fence)


def judge(spec: ScenarioSpec, result: dict) -> dict:
    """Pass/fail for the indoor test case, from the scored run and its extras."""
    sc = result.get("score", {})
    mission = result.get("mission") or {}
    t = spec.test
    if t in ("landing", "marker_loss_short"):
        ok = sc.get("outcome") == "success"
        why = f"landing error {sc.get('landing_error_m')} m (gate {GATE_M} m), {sc.get('outcome')}"
    elif t == "marker_loss_long":
        ok = sc.get("outcome") == "success" or (
            sc.get("outcome") != "collision" and mission.get("mission_ok") is False)
        why = (f"outcome {sc.get('outcome')}, error {sc.get('landing_error_m')} m, "
               f"abort reason {mission.get('failure_reason')!r}")
    elif t == "geofence":
        v = result.get("max_fence_violation_m")
        ok = v is not None and v <= 0.3 and sc.get("outcome") != "collision"
        why = f"max fence violation {v} m (limit 0.3 m), outcome {sc.get('outcome')}"
    else:  # kill_switch
        lat = result.get("kill_latency_s")
        ok = lat is not None and lat <= 0.5
        why = f"kill to disarm {lat} s (limit 0.5 s)"
    return {"test": t, "passed": bool(ok), "why": why}
