"""ROS 2 node: autonomous marker landing (MLS-V1/V2/V3) over PX4 offboard control.

Subscribes (PX4 via uXRCE-DDS):
  /fmu/out/vehicle_status, vehicle_local_position, vehicle_attitude, vehicle_land_detected
Subscribes (perception):
  /dtp/marker/detections  geometry_msgs/PoseArray, marker centres in the down camera optical frame
  /dtp/cam_fwd/depth      sensor_msgs/Image (32FC1), forward depth camera (V2/V3 only)
Publishes:
  /fmu/in/offboard_control_mode, trajectory_setpoint, vehicle_command
  /dtp/landing/state      std_msgs/String, the mission state on every change
  /dtp/landing/result     std_msgs/String, JSON summary once the mission ends

Version "pld" is the PX4 precision-landing baseline: V1's search and marker
validation, then PX4's own AUTO_PRECLAND mode fed with the marker position as
MAVLink LANDING_TARGET (``mavlink_target_port``, PX4 SITL onboard link 14580).

Parameters set the version, the GPS estimate of the landing site and mission tuning.
Run with use_sim_time:=true in simulation; all timeouts are in vehicle time.
"""

from __future__ import annotations

import bisect
import json
import math
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleAttitude,
                          VehicleCommand, VehicleLandDetected, VehicleLocalPosition,
                          VehicleStatus)
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from dtp_landing.geometry import (DOWN_CAM_OPTICAL_TO_FRD, FWD_CAM_OPTICAL_TO_FRD,
                                  camera_points_to_ned, enu_to_ned, yaw_from_quat_wxyz)
from dtp_landing.mission import Mission, MissionConfig, State, straight_line_planner
from dtp_landing.mavlink_lite import LandingTargetSender
from dtp_landing.planners import make_planner


def _px4_topic(base, msg_type):
    v = int(getattr(msg_type, "MESSAGE_VERSION", 0))
    return f"{base}_v{v}" if v else base


def _px4_qos():
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    return QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      history=HistoryPolicy.KEEP_LAST, depth=5)


def _stats_ms(xs):
    """mean / p95 / max in milliseconds of a list of seconds (None if empty)."""
    if not xs:
        return None
    v = sorted(xs)
    return {"n": len(v), "mean": round(1000 * sum(v) / len(v), 1),
            "p95": round(1000 * v[int(0.95 * (len(v) - 1))], 1), "max": round(1000 * v[-1], 1)}


class LandingNode(Node):
    def __init__(self) -> None:
        super().__init__("landing")
        p = self.declare_parameter
        p("version", "v1")
        p("mavlink_target_port", 14580)  # PX4 onboard MAVLink link (pld baseline)
        p("target_enu", [0.0, 0.0, 0.0])  # GPS estimate of the landing site, world ENU
        p("cruise_alt_m", 10.0)
        p("search_alt_m", 8.0)
        p("centre_tolerance_m", 0.35)  # horizontal error allowed before stepping down
        p("final_descent_alt_m", 1.5)  # hand over to PX4 Land below this height
        p("descent_step_m", 1.0)
        p("spiral_max_radius_m", 9.0)  # search spiral; small indoors where the site is surveyed
        p("spiral_step_m", 2.5)
        p("cruise_speed_mps", 3.0)
        p("mission_timeout_s", 300.0)
        # PX4 evaluates pre_flight_checks_pass for its current mode (Hold), which needs a
        # global position. Indoors (no GPS) that never passes; wait for a valid local
        # position instead and let PX4 run its offboard arming checks when we arm.
        p("wait_for_px4_checks", True)
        p("down_cam_offset_frd", [0.0, 0.0, -0.10])
        p("fwd_cam_offset_frd", [0.12, -0.03, -0.242])
        p("depth_stride", 2)
        p("depth_period_s", 0.4)
        p("max_map_yaw_rate", 0.35)  # rad/s; depth frames above this are not mapped
        p("map_dump_path", "")
        p("debug_frames", False)  # also dump per-frame depth hits (large)  # write occupied voxel centres (NED) here at exit
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.version = str(g("version")).lower()
        self.wait_px4 = bool(g("wait_for_px4_checks"))
        target_ned = enu_to_ned(g("target_enu"))
        cfg = MissionConfig(target_ned=(float(target_ned[0]), float(target_ned[1])),
                            ground_d=float(target_ned[2]),
                            cruise_alt_m=float(g("cruise_alt_m")),
                            search_alt_m=float(g("search_alt_m")),
                            centre_tolerance_m=float(g("centre_tolerance_m")),
                            final_descent_alt_m=float(g("final_descent_alt_m")),
                            descent_step_m=float(g("descent_step_m")),
                            spiral_max_radius_m=float(g("spiral_max_radius_m")),
                            spiral_step_m=float(g("spiral_step_m")),
                            cruise_speed_mps=float(g("cruise_speed_mps")),
                            mission_timeout_s=float(g("mission_timeout_s")),
                            precland_handover=self.version == "pld")
        self.lt_sender = (LandingTargetSender(("127.0.0.1", int(g("mavlink_target_port"))))
                          if self.version == "pld" else None)
        self.map_planner = make_planner(self.version)
        planner = self.map_planner.plan if self.map_planner is not None else straight_line_planner
        self.mission = Mission(cfg, planner=planner,
                               blocked=None if self.map_planner is None else self.map_planner.blocked)
        self.down_offset = np.array(g("down_cam_offset_frd"), dtype=float)
        self.fwd_offset = np.array(g("fwd_cam_offset_frd"), dtype=float)
        self.depth_stride = int(g("depth_stride"))
        self.depth_period = float(g("depth_period_s"))
        self.last_depth_t = -1e9
        self.map_dump_path = str(g("map_dump_path"))
        self.frame_log = []
        self.debug_frames = bool(g("debug_frames"))
        self.max_map_yaw_rate = float(g("max_map_yaw_rate"))
        self.depth_skipped = 0

        self.status: VehicleStatus | None = None
        self.landed = True
        self.pos: np.ndarray | None = None
        # (t_s, q_wxyz, pos_ned) history to place each detection at its capture time.
        self.history: deque = deque(maxlen=400)
        self.offsets: deque = deque(maxlen=300)
        self.att_q = np.array([1.0, 0.0, 0.0, 0.0])
        self.depth_k: np.ndarray | None = None
        self.offboard_ticks = 0
        self.last_cmd_t = -1e9
        self.land_sent = False
        self.finished = False
        self.last_state = None
        self.detections = 0
        self.det_ages: list = []
        self.tick_periods: list = []
        self.last_tick_t = None
        self.max_alt = 0.0
        self.t_start: float | None = None
        self.pose_lookups = 0
        self.pose_fallbacks = 0
        self.pose_gap_sum = 0.0
        self.n_pos = self.n_att = 0
        self.img_lag_sum = 0.0
        self.n_img = 0

        qos = _px4_qos()
        self.create_subscription(VehicleStatus, _px4_topic("/fmu/out/vehicle_status", VehicleStatus),
                                 self._on_status, qos)
        self.create_subscription(VehicleLocalPosition,
                                 _px4_topic("/fmu/out/vehicle_local_position", VehicleLocalPosition),
                                 self._on_pos, qos)
        self.create_subscription(VehicleAttitude, _px4_topic("/fmu/out/vehicle_attitude", VehicleAttitude),
                                 self._on_att, qos)
        self.create_subscription(VehicleLandDetected,
                                 _px4_topic("/fmu/out/vehicle_land_detected", VehicleLandDetected),
                                 self._on_land, qos)
        self.create_subscription(PoseArray, "/dtp/marker/detections", self._on_dets, 10)
        # Independent safety layer (dtp_test.safety_monitor): on abort, stand down at once
        # and leave the vehicle to it (it brakes, then lands; or the kill switch disarmed it).
        self.create_subscription(String, "/dtp/safety/abort", self._on_safety_abort, 10)
        if self.map_planner is not None:
            self.create_subscription(CameraInfo, "/dtp/cam_fwd/camera_info", self._on_depth_info,
                                     qos_profile_sensor_data)
            self.create_subscription(Image, "/dtp/cam_fwd/depth", self._on_depth,
                                     qos_profile_sensor_data)

        self.ocm_pub = self.create_publisher(
            OffboardControlMode, _px4_topic("/fmu/in/offboard_control_mode", OffboardControlMode), qos)
        self.sp_pub = self.create_publisher(
            TrajectorySetpoint, _px4_topic("/fmu/in/trajectory_setpoint", TrajectorySetpoint), qos)
        self.cmd_pub = self.create_publisher(
            VehicleCommand, _px4_topic("/fmu/in/vehicle_command", VehicleCommand), 10)
        self.state_pub = self.create_publisher(String, "/dtp/landing/state", 10)
        self.result_pub = self.create_publisher(String, "/dtp/landing/result", 10)
        self.create_timer(0.1, self._tick)
        self.get_logger().info(f"landing node {self.version}: target NED {cfg.target_ned}")

    # ------------------------------------------------------------- helpers
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _us(self) -> int:
        return int(self.get_clock().now().nanoseconds / 1000)

    def _command(self, command: int, **params: float) -> None:
        msg = VehicleCommand()
        msg.timestamp = self._us()
        msg.command = command
        for i in range(1, 8):
            setattr(msg, f"param{i}", float(params.get(f"param{i}", 0.0)))
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.cmd_pub.publish(msg)

    def _pose_at(self, t: float):
        """Attitude and position at time ``t``, interpolated (falls back to latest)."""
        if not self.history:
            return self.att_q, self.pos
        times = [h[0] for h in self.history]
        i = bisect.bisect_left(times, t)
        self.pose_lookups += 1
        if 0 < i < len(times):
            t0, t1 = times[i - 1], times[i]
            self.pose_gap_sum += min(t - t0, t1 - t)
            if t1 - t0 < 0.5:
                a = (t - t0) / max(t1 - t0, 1e-9)
                q0, q1 = self.history[i - 1][1], self.history[i][1]
                if np.dot(q0, q1) < 0:
                    q1 = -q1
                q = (1 - a) * q0 + a * q1
                p = (1 - a) * self.history[i - 1][2] + a * self.history[i][2]
                return q / np.linalg.norm(q), p
        j = min(max(i, 0), len(times) - 1)
        if abs(times[j] - t) > 0.5:
            self.pose_fallbacks += 1
            j = len(times) - 1
        self.pose_gap_sum += abs(times[j] - t)
        return self.history[j][1], self.history[j][2]

    # ------------------------------------------------------------- callbacks
    def _on_status(self, msg: VehicleStatus) -> None:
        self.status = msg

    def _on_land(self, msg: VehicleLandDetected) -> None:
        self.landed = bool(msg.landed)

    def _on_att(self, msg: VehicleAttitude) -> None:
        self.n_att += 1
        self.att_q = np.array(msg.q, dtype=float)

    def _on_pos(self, msg: VehicleLocalPosition) -> None:
        if not (msg.xy_valid and msg.z_valid):
            return
        self.n_pos += 1
        self.pos = np.array([msg.x, msg.y, msg.z], dtype=float)
        self.max_alt = max(self.max_alt, -float(msg.z))
        # PX4 timestamps are dense and exact but in PX4's own time base; image stamps are
        # in the Gazebo/ROS clock. Map one onto the other with the smallest observed
        # (arrival - stamp) over a sliding window: latency is never negative, and the
        # ROS clock only advances in steps, so the minimum is the cleanest estimate.
        ts = msg.timestamp * 1e-6
        self.offsets.append(self._now() - ts)
        offset = min(self.offsets)
        self.history.append((ts + offset, self.att_q.copy(), self.pos.copy()))

    def _on_dets(self, msg: PoseArray) -> None:
        if self.pos is None or not msg.poses:
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.det_ages.append(self._now() - t)  # capture -> landing node, incl. detector time
        q, pos = self._pose_at(t)
        pts = np.array([[p.position.x, p.position.y, p.position.z] for p in msg.poses])
        ned = camera_points_to_ned(pts, DOWN_CAM_OPTICAL_TO_FRD, self.down_offset, q, pos)
        for n in ned:
            self.detections += 1
            self.mission.add_detection(self._now(), n)

    def _on_depth_info(self, msg: CameraInfo) -> None:
        self.depth_k = np.array(msg.k, dtype=float).reshape(3, 3)

    def _on_depth(self, msg: Image) -> None:
        if self.depth_k is None or self.pos is None or msg.encoding != "32FC1":
            return
        if self._now() - self.last_depth_t < self.depth_period:
            return
        self.last_depth_t = self._now()
        self.n_img += 1
        self.img_lag_sum += self._now() - (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        depth = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width)
        s = self.depth_stride
        sub = depth[::s, ::s]
        vs, us = np.mgrid[0:msg.height:s, 0:msg.width:s]
        valid = np.isfinite(sub) & (sub > 0.2)
        far = valid & (sub > 15.0)  # free-space rays without a hit
        hit = valid & ~far
        k = self.depth_k
        z = np.where(far, 15.0, sub)
        x = (us - k[0, 2]) / k[0, 0] * z
        y = (vs - k[1, 2]) / k[1, 1] * z
        pts = np.stack([x, y, z], axis=-1)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.det_ages.append(self._now() - t)  # capture -> landing node, incl. detector time
        q, pos = self._pose_at(t)
        # Skip frames taken while turning fast: small timing errors then smear the
        # whole frame sideways, and the global map (V3) would keep the ghosts.
        q_prev, _ = self._pose_at(t - 0.2)
        dyaw = abs((yaw_from_quat_wxyz(q) - yaw_from_quat_wxyz(q_prev) + math.pi) % (2 * math.pi) - math.pi)
        if dyaw / 0.2 > self.max_map_yaw_rate:
            self.depth_skipped += 1
            return
        if self.map_dump_path:
            self.frame_log.append([round(t, 3), round(self._now(), 3)] + [round(float(v), 4) for v in q]
                                  + [round(float(v), 3) for v in pos])
        origin = camera_points_to_ned(np.zeros((1, 3)), FWD_CAM_OPTICAL_TO_FRD, self.fwd_offset, q, pos)[0]
        hits = camera_points_to_ned(pts[hit], FWD_CAM_OPTICAL_TO_FRD, self.fwd_offset, q, pos)
        if self.debug_frames and len(self.frame_log):
            self.frame_log[-1].append(np.round(hits[::3], 2).tolist())
        frees = camera_points_to_ned(pts[far], FWD_CAM_OPTICAL_TO_FRD, self.fwd_offset, q, pos)
        self.map_planner.integrate(origin, hits, frees, self._now())

    # ------------------------------------------------------------- main loop
    def _tick(self) -> None:
        if self.finished:
            return
        now_t = self._now()
        if self.last_tick_t is not None:
            self.tick_periods.append(now_t - self.last_tick_t)
        self.last_tick_t = now_t
        s = self.status
        if s is None or self.pos is None:
            self.get_logger().info("waiting for PX4...", throttle_duration_sec=5.0)
            return
        now = self._now()
        armed = s.arming_state == VehicleStatus.ARMING_STATE_ARMED
        offboard = s.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

        if self.t_start is None:
            ready = s.pre_flight_checks_pass if self.wait_px4 else self.pos is not None
            if not ready:
                self.get_logger().info("waiting for pre-flight checks...", throttle_duration_sec=5.0)
                return
            self.t_start = now

        cmd = self.mission.step(now, self.pos, landed=self.landed and self.land_sent)
        if self.mission.state != self.last_state:
            self.last_state = self.mission.state
            self.get_logger().info(f"state -> {self.last_state.value} "
                                   f"({self.mission.log[-1][1] if self.mission.log else ''})")
            self.state_pub.publish(String(data=self.last_state.value))

        if cmd.kind == "precland":
            if cmd.position_ned is not None:
                self.lt_sender.send(cmd.position_ned)
            in_precland = s.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_PRECLAND
            if not in_precland and now - self.last_cmd_t > 1.0:
                # main mode AUTO (4), sub mode PRECLAND (9)
                self._command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=4.0, param3=9.0)
                self.last_cmd_t = now
            self.land_sent = True
            return
        if cmd.kind in ("land", "failsafe"):
            if not self.land_sent or now - self.last_cmd_t > 2.0:
                self._command(VehicleCommand.VEHICLE_CMD_NAV_LAND,
                              param4=math.nan, param5=math.nan, param6=math.nan, param7=math.nan)
                self.last_cmd_t = now
                self.land_sent = True
            if cmd.kind == "failsafe" and (self.landed or not armed):
                self._finish(False)
            return
        if cmd.kind == "done":
            if not armed or now - self.last_cmd_t > 3.0:
                if armed:
                    self._command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=0.0)
                    self.last_cmd_t = now
                else:
                    self._finish(True)
            return

        # Offboard streaming: PX4 needs setpoints before it accepts the mode switch.
        sp_pos = cmd.position_ned if cmd.position_ned is not None else self.pos
        ocm = OffboardControlMode()
        ocm.timestamp = self._us()
        ocm.position = True
        self.ocm_pub.publish(ocm)
        sp = TrajectorySetpoint()
        sp.timestamp = self._us()
        sp.position = [float(v) for v in sp_pos]
        sp.velocity = [math.nan] * 3
        sp.acceleration = [math.nan] * 3
        sp.yaw = float(cmd.yaw)
        self.sp_pub.publish(sp)
        self.offboard_ticks += 1

        if self.offboard_ticks > 15 and (not offboard or not armed) and now - self.last_cmd_t > 1.0:
            if not offboard:
                self._command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
            if not armed:
                self._command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
            self.last_cmd_t = now

    def _on_safety_abort(self, msg: String) -> None:
        if self.finished:
            return
        self.mission.failure_reason = f"safety abort: {msg.data}"
        self.get_logger().warn(f"safety abort ({msg.data}): landing system standing down")
        self._finish(False)

    def _finish(self, ok: bool) -> None:
        self.finished = True
        m = self.mission.marker_estimate
        result = {
            "version": self.version,
            "mission_ok": ok,
            "final_state": self.mission.state.value,
            "landing_targets_sent": None if self.lt_sender is None else self.lt_sender.sent,
            "failure_reason": self.mission.failure_reason,
            "final_position_ned": [round(float(v), 3) for v in self.pos],
            "marker_estimate_ned": None if m is None else [round(float(v), 3) for v in m],
            "detections": self.detections,
            "pose_sync": {"lookups": self.pose_lookups, "fallbacks": self.pose_fallbacks,
                          "mean_gap_s": round(self.pose_gap_sum / max(1, self.pose_lookups), 4),
                          "pos_msgs": self.n_pos, "att_msgs": self.n_att,
                          "mean_depth_lag_s": round(self.img_lag_sum / max(1, self.n_img), 4),
                          "depth_frames": self.n_img, "depth_skipped_turning": self.depth_skipped},
            "planner": None if self.map_planner is None else {
                "name": self.map_planner.name, "plans": self.map_planner.plans,
                "fallbacks": self.map_planner.fallbacks,
                "occupied_voxels": len(self.map_planner.map.occupied_keys())},
            "latency": {"detection_age_ms": _stats_ms(self.det_ages),
                        "control_period_ms": _stats_ms(self.tick_periods)},
            "duration_s": round(self._now() - (self.t_start or self._now()), 1),
            "log": [[round(t - (self.t_start or 0.0), 1), e] for t, e in self.mission.log],
        }
        txt = json.dumps(result)
        self.get_logger().info(f"RESULT {txt}")
        self.result_pub.publish(String(data=txt))


def dump_map(node: "LandingNode") -> None:
    if not node.map_dump_path or node.map_planner is None:
        return
    m = node.map_planner.map
    pts = [m.centre(k).tolist() for k in m.occupied_keys()]
    with open(node.map_dump_path, "w") as f:
        json.dump({"resolution": m.res, "occupied_ned": pts, "frames": node.frame_log}, f)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LandingNode()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
        # give the result message a moment to go out
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        dump_map(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
