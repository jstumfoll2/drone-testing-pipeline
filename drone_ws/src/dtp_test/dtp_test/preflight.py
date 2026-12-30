"""Scripted pre-flight checklist: every item must pass before the landing system may arm.

The paper's indoor and field stages start each flight with a checklist. This
one checks the live system over ROS 2 and prints a pass/fail table. The same
script works on the simulator and on the real vehicle; items that do not apply
(no mocap outdoors) are switched off with parameters.

  ros2 run dtp_test preflight --ros-args -p require_mocap:=true -p require_safety:=true
  (exit code 0 = go, 1 = no-go; -p json_out:=checklist.json writes the table)

Items: PX4 link, PX4's own pre-flight checks, local position valid, vehicle
disarmed and on the ground, battery, down camera streaming with calibration,
marker detector running, mocap stream rate (indoor), safety monitor heartbeat
with geofence and kill switch armed (indoor).
"""

from __future__ import annotations

import json
import sys
import time
from dataclasses import asdict, dataclass
from typing import List


# PX4 health_component_t bit names (src/lib/events/enums.json), for health_report flags.
HEALTH_COMPONENTS = ["none", "absolute_pressure", "differential_pressure", "gps", "optical_flow",
                     "vision_position", "distance_sensor", "remote_control", "motors_escs", "utm", "logging",
                     "battery", "communication_links", "rate_controller", "attitude_controller",
                     "position_controller", "attitude_estimate", "local_position_estimate", "mission",
                     "avoidance", "system", "camera", "gimbal", "payload", "global_position_estimate",
                     "storage", "parachute", "magnetometer", "accel", "gyro", "open_drone_id"]


def health_names(flags: int) -> List[str]:
    return [n for i, n in enumerate(HEALTH_COMPONENTS) if flags >> i & 1]


@dataclass
class Item:
    name: str
    passed: bool
    detail: str


def evaluate(obs: dict, require_mocap: bool, require_safety: bool, min_battery: float = 0.5,
             min_cam_hz: float = 5.0, min_mocap_hz: float = 30.0, require_px4_checks: bool = True) -> List[Item]:
    """Turn observations (counts, last messages) into checklist items (ROS-free, testable)."""
    dur = max(obs.get("duration_s", 1.0), 1e-3)
    st = obs.get("status")
    lp = obs.get("local_position")
    items = [
        Item("PX4 link", st is not None, "vehicle_status received" if st else "no vehicle_status"),
        Item("PX4 pre-flight checks", bool(st and st.get("pre_flight_checks_pass")) or (
            st is not None and not require_px4_checks),
             "pass" if st and st.get("pre_flight_checks_pass") else
             "not required: PX4 reports for its current mode (Hold), which needs GPS; it checks offboard "
             "arming itself at arm time" if not require_px4_checks else
             "failing: " + (", ".join(health_names(obs.get("arming_errors", 0))) or "see PX4 console / QGC")),
        Item("local position valid", bool(lp and lp.get("xy_valid") and lp.get("z_valid")),
             f"xy_valid={lp and lp.get('xy_valid')} z_valid={lp and lp.get('z_valid')}"),
        Item("disarmed and on the ground", bool(st and not st.get("armed") and obs.get("landed", False)),
             f"armed={st and st.get('armed')} landed={obs.get('landed')}"),
    ]
    batt = obs.get("battery")
    items.append(Item("battery", batt is None or batt >= min_battery,
                      "no battery topic (sim)" if batt is None else f"{batt * 100:.0f}% (min {min_battery * 100:.0f}%)"))
    cam_hz = obs.get("camera_msgs", 0) / dur
    items.append(Item("down camera streaming", cam_hz >= min_cam_hz, f"{cam_hz:.1f} Hz (min {min_cam_hz})"))
    items.append(Item("camera calibration", obs.get("camera_info", False), "camera_info received"
                      if obs.get("camera_info") else "no camera_info"))
    items.append(Item("marker detector running", obs.get("detector_publishers", 0) > 0,
                      f"{obs.get('detector_publishers', 0)} publisher(s) on /dtp/marker/detections"))
    if require_mocap:
        hz = obs.get("mocap_msgs", 0) / dur
        items.append(Item("mocap / external vision", hz >= min_mocap_hz, f"{hz:.0f} Hz (min {min_mocap_hz:.0f})"))
    if require_safety:
        hb = obs.get("safety_state")
        items.append(Item("safety monitor (geofence + kill switch)", hb == "ok",
                          f"heartbeat {hb!r}" if hb else "no heartbeat on /dtp/safety/heartbeat"))
    return items


def main(argv=None) -> int:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import String
    from px4_msgs.msg import (BatteryStatus, HealthReport, VehicleLandDetected, VehicleLocalPosition,
                              VehicleOdometry, VehicleStatus)

    from dtp_landing.landing_node import _px4_qos, _px4_topic

    rclpy.init(args=argv)
    node = Node("preflight")
    p = node.declare_parameter
    window = float(p("window_s", 5.0).value)
    timeout = float(p("timeout_s", 60.0).value)
    req_mocap = bool(p("require_mocap", False).value)
    req_safety = bool(p("require_safety", False).value)
    req_px4 = bool(p("require_px4_checks", True).value)
    out = str(p("json_out", "").value)
    image_topic = str(p("image_topic", "/dtp/cam_down/image_raw").value)
    info_topic = str(p("camera_info_topic", "/dtp/cam_down/camera_info").value)
    obs = {"camera_msgs": 0, "mocap_msgs": 0}

    def on_status(m):
        obs["status"] = {"pre_flight_checks_pass": bool(m.pre_flight_checks_pass),
                         "armed": m.arming_state == VehicleStatus.ARMING_STATE_ARMED}

    def on_lp(m):
        obs["local_position"] = {"xy_valid": bool(m.xy_valid), "z_valid": bool(m.z_valid)}

    def count(key):
        def cb(_m):
            obs[key] += 1
        return cb

    q = _px4_qos()
    node.create_subscription(VehicleStatus, _px4_topic("/fmu/out/vehicle_status", VehicleStatus), on_status, q)
    node.create_subscription(VehicleLocalPosition,
                             _px4_topic("/fmu/out/vehicle_local_position", VehicleLocalPosition), on_lp, q)
    node.create_subscription(VehicleLandDetected,
                             _px4_topic("/fmu/out/vehicle_land_detected", VehicleLandDetected),
                             lambda m: obs.__setitem__("landed", bool(m.landed)), q)
    node.create_subscription(BatteryStatus, _px4_topic("/fmu/out/battery_status", BatteryStatus),
                             lambda m: obs.__setitem__("battery", float(m.remaining)), q)
    node.create_subscription(Image, image_topic, count("camera_msgs"), qos_profile_sensor_data)
    node.create_subscription(CameraInfo, info_topic,
                             lambda m: obs.__setitem__("camera_info", True), qos_profile_sensor_data)
    node.create_subscription(VehicleOdometry, _px4_topic("/fmu/in/vehicle_visual_odometry", VehicleOdometry),
                             count("mocap_msgs"), qos_profile_sensor_data)
    node.create_subscription(HealthReport, _px4_topic("/fmu/out/health_report", HealthReport),
                             lambda m: obs.__setitem__("arming_errors", int(m.arming_check_error_flags)), q)
    node.create_subscription(String, "/dtp/safety/heartbeat",
                             lambda m: obs.__setitem__("safety_state", m.data), 10)

    t_end = time.time() + timeout
    items: List[Item] = []
    while time.time() < t_end:
        obs["camera_msgs"] = obs["mocap_msgs"] = 0
        # Rates per second of the node's clock: sim time with use_sim_time:=true, so the
        # checklist does not fail a slow (real-time factor < 1) simulation.
        t0, w0 = node.get_clock().now().nanoseconds / 1e9, time.time()
        while time.time() - w0 < 6 * window:
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.get_clock().now().nanoseconds / 1e9 - t0 >= window:
                break
        obs["duration_s"] = max(1e-3, node.get_clock().now().nanoseconds / 1e9 - t0)
        obs["detector_publishers"] = node.count_publishers("/dtp/marker/detections")
        items = evaluate(obs, req_mocap, req_safety, require_px4_checks=req_px4)
        if all(i.passed for i in items):
            break
    go = bool(items) and all(i.passed for i in items)
    width = max(len(i.name) for i in items)
    for i in items:
        print(f"[preflight] {'PASS' if i.passed else 'FAIL'}  {i.name:<{width}}  {i.detail}", flush=True)
    print(f"[preflight] {'GO' if go else 'NO-GO'}", flush=True)
    if out:
        with open(out, "w") as f:
            json.dump({"go": go, "items": [asdict(i) for i in items]}, f, indent=1)
    node.destroy_node()
    rclpy.shutdown()
    return 0 if go else 1


if __name__ == "__main__":
    sys.exit(main())
