"""flight_report.summarise on synthetic messages (no bag file or ROS graph needed)."""

import json
from types import SimpleNamespace as NS

from dtp_test.flight_report import _base, summarise


def test_base_strips_message_version_suffix():
    assert _base("/fmu/out/vehicle_status_v1") == "vehicle_status"
    assert _base("/fmu/out/vehicle_local_position") == "vehicle_local_position"
    assert _base("/fmu/in/vehicle_command") == "vehicle_command"


def test_summarise_timeline_result_and_tracking():
    s = 1_000_000_000
    msgs = [
        ("/dtp/landing/state", NS(data="TAKEOFF"), 0),
        ("/fmu/out/vehicle_status_v1", NS(nav_state=14, arming_state=2, failsafe=False), 0),
        ("/fmu/in/trajectory_setpoint", NS(position=[0.0, 0.0, -5.0]), 0),
        ("/fmu/out/vehicle_local_position", NS(x=0.0, y=0.0, z=-4.0), 1 * s),
        ("/dtp/landing/state", NS(data="TAKEOFF"), 1 * s),
        ("/dtp/landing/state", NS(data="TRANSIT"), 2 * s),
        ("/fmu/out/vehicle_local_position", NS(x=3.0, y=4.0, z=-5.0), 3 * s),
        ("/dtp/marker/detections", NS(poses=[1, 2]), 3 * s),
        ("/dtp/landing/result", NS(data=json.dumps({"mission_ok": True})), 4 * s),
    ]
    out = summarise(msgs)
    assert out["states"] == [(0.0, "TAKEOFF"), (2.0, "TRANSIT")]
    assert out["result"] == {"mission_ok": True}
    assert out["detections"]["markers"] == 2 and out["detections"]["messages"] == 1
    assert out["duration_s"] == 2.0
    assert abs(out["path_length_m"] - 5.1) < 0.05
    assert out["px4"]["nav_state_changes"] == [(0.0, 14)]
    assert out["setpoint_tracking_m"]["median"] in (1.0, 5.0)
