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
                                  camera_points_to_ned, enu_to_ned)
from dtp_landing.mission import Mission, MissionConfig, State, straight_line_planner
from dtp_landing.planners import make_planner


def _px4_topic(base, msg_type):
    v = int(getattr(msg_type, "MESSAGE_VERSION", 0))
    return f"{base}_v{v}" if v else base


def _px4_qos():
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    return QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      history=HistoryPolicy.KEEP_LAST, depth=5)


class LandingNode(Node):
    def __init__(self) -> None:
        super().__init__("landing")
        p = self.declare_parameter
        p("version", "v1")
        p("target_enu", [0.0, 0.0, 0.0])  # GPS estimate of the landing site, world ENU
        p("cruise_alt_m", 10.0)
        p("search_alt_m", 8.0)
        p("cruise_speed_mps", 3.0)
        p("mission_timeout_s", 300.0)
        p("down_cam_offset_frd", [0.0, 0.0, -0.10])
        p("fwd_cam_offset_frd", [0.12, -0.03, -0.242])
        p("depth_stride", 2)
        p("depth_period_s", 0.4)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.version = str(g("version")).lower()
        target_ned = enu_to_ned(g("target_enu"))
        cfg = MissionConfig(target_ned=(float(target_ned[0]), float(target_ned[1])),
                            ground_d=float(target_ned[2]),
                            cruise_alt_m=float(g("cruise_alt_m")),
                            search_alt_m=float(g("search_alt_m")),
                            cruise_speed_mps=float(g("cruise_speed_mps")),
                            mission_timeout_s=float(g("mission_timeout_s")))
        self.map_planner = make_planner(self.version)
        planner = self.map_planner.plan if self.map_planner is not None else straight_line_planner
        self.mission = Mission(cfg, planner=planner)
        self.down_offset = np.array(g("down_cam_offset_frd"), dtype=float)
        self.fwd_offset = np.array(g("fwd_cam_offset_frd"), dtype=float)
        self.depth_stride = int(g("depth_stride"))
        self.depth_period = float(g("depth_period_s"))
        self.last_depth_t = -1e9

        self.status: VehicleStatus | None = None
        self.landed = True
        self.pos: np.ndarray | None = None
        # (t_s, q_wxyz, pos_ned) history to place each detection at its capture time.
        self.history: deque = deque(maxlen=400)
        self.att_q = np.array([1.0, 0.0, 0.0, 0.0])
        self.depth_k: np.ndarray | None = None
        self.offboard_ticks = 0
        self.last_cmd_t = -1e9
        self.land_sent = False
        self.finished = False
        self.last_state = None
        self.detections = 0
        self.max_alt = 0.0
        self.t_start: float | None = None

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
        """Attitude and position closest to time ``t`` (falls back to latest)."""
        if not self.history:
            return self.att_q, self.pos
        times = [h[0] for h in self.history]
        i = bisect.bisect_left(times, t)
        cands = [j for j in (i - 1, i) if 0 <= j < len(times)]
        j = min(cands, key=lambda k: abs(times[k] - t))
        if abs(times[j] - t) > 0.5:
            j = len(times) - 1
        return self.history[j][1], self.history[j][2]

    # ------------------------------------------------------------- callbacks
    def _on_status(self, msg: VehicleStatus) -> None:
        self.status = msg

    def _on_land(self, msg: VehicleLandDetected) -> None:
        self.landed = bool(msg.landed)

    def _on_att(self, msg: VehicleAttitude) -> None:
        self.att_q = np.array(msg.q, dtype=float)

    def _on_pos(self, msg: VehicleLocalPosition) -> None:
        if not (msg.xy_valid and msg.z_valid):
            return
        self.pos = np.array([msg.x, msg.y, msg.z], dtype=float)
        self.max_alt = max(self.max_alt, -float(msg.z))
        self.history.append((msg.timestamp * 1e-6, self.att_q.copy(), self.pos.copy()))

    def _on_dets(self, msg: PoseArray) -> None:
        if self.pos is None or not msg.poses:
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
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
        q, pos = self._pose_at(t)
        origin = camera_points_to_ned(np.zeros((1, 3)), FWD_CAM_OPTICAL_TO_FRD, self.fwd_offset, q, pos)[0]
        hits = camera_points_to_ned(pts[hit], FWD_CAM_OPTICAL_TO_FRD, self.fwd_offset, q, pos)
        frees = camera_points_to_ned(pts[far], FWD_CAM_OPTICAL_TO_FRD, self.fwd_offset, q, pos)
        self.map_planner.integrate(origin, hits, frees, self._now())

    # ------------------------------------------------------------- main loop
    def _tick(self) -> None:
        if self.finished:
            return
        s = self.status
        if s is None or self.pos is None:
            self.get_logger().info("waiting for PX4...", throttle_duration_sec=5.0)
            return
        now = self._now()
        armed = s.arming_state == VehicleStatus.ARMING_STATE_ARMED
        offboard = s.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

        if self.t_start is None:
            if not s.pre_flight_checks_pass:
                self.get_logger().info("waiting for pre-flight checks...", throttle_duration_sec=5.0)
                return
            self.t_start = now

        cmd = self.mission.step(now, self.pos, landed=self.landed and self.land_sent)
        if self.mission.state != self.last_state:
            self.last_state = self.mission.state
            self.get_logger().info(f"state -> {self.last_state.value} "
                                   f"({self.mission.log[-1][1] if self.mission.log else ''})")
            self.state_pub.publish(String(data=self.last_state.value))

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

    def _finish(self, ok: bool) -> None:
        self.finished = True
        m = self.mission.marker_estimate
        result = {
            "version": self.version,
            "mission_ok": ok,
            "final_state": self.mission.state.value,
            "failure_reason": self.mission.failure_reason,
            "final_position_ned": [round(float(v), 3) for v in self.pos],
            "marker_estimate_ned": None if m is None else [round(float(v), 3) for v in m],
            "detections": self.detections,
            "planner": None if self.map_planner is None else {
                "name": self.map_planner.name, "plans": self.map_planner.plans,
                "fallbacks": self.map_planner.fallbacks,
                "occupied_voxels": len(self.map_planner.map.occupied_keys())},
            "duration_s": round(self._now() - (self.t_start or self._now()), 1),
            "log": [[round(t - (self.t_start or 0.0), 1), e] for t, e in self.mission.log],
        }
        txt = json.dumps(result)
        self.get_logger().info(f"RESULT {txt}")
        self.result_pub.publish(String(data=txt))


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
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
