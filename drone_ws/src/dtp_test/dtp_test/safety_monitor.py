"""Safety monitor (ROS 2 node): geofence and kill switch, independent of the landing system.

Plays the role of the paper's indoor safety layer (geofence plus a safety pilot
with a kill switch). It watches PX4's local position on its own and:

- geofence: predicts where the vehicle would stop (position + reaction distance
  + braking distance) and, if that point leaves the fence box, tells the landing
  system to stand down (``/dtp/safety/abort``), switches PX4 to Hold to brake,
  then lands in place;
- kill switch: on ``/dtp/safety/kill`` it force-disarms PX4 (motors stop, even in
  the air) and reports the time from the request to PX4 reporting disarmed.

It publishes ``/dtp/safety/heartbeat`` so the pre-flight checklist can confirm it
is running. The fence is a box in PX4's local NED frame:
``fence_ned: [n_min, n_max, e_min, e_max, up_max]``.
"""

from __future__ import annotations

import math
import sys
from typing import Optional, Sequence

# Conservative: PX4 Hold brakes with jerk-limited deceleration, and the mode switch
# goes through DDS; measured overshoot with 0.4 s / 3 m/s^2 was ~1 m at 3 m/s.
REACTION_S = 0.6
BRAKE_MPS2 = 1.5


def stop_point(pos: Sequence[float], vel: Sequence[float]):
    """Where the vehicle stops if it starts braking after the reaction time."""
    sp = math.hypot(vel[0], vel[1])
    if sp < 1e-6:
        return list(pos)
    d = sp * REACTION_S + sp * sp / (2 * BRAKE_MPS2)
    return [pos[0] + vel[0] / sp * d, pos[1] + vel[1] / sp * d, pos[2] + vel[2] * REACTION_S]


def fence_violation(p: Sequence[float], fence: Sequence[float]) -> float:
    """Distance (m) by which NED point p lies outside the fence box (0 inside)."""
    n0, n1, e0, e1, up = fence
    dn = max(n0 - p[0], 0.0, p[0] - n1)
    de = max(e0 - p[1], 0.0, p[1] - e1)
    du = max(-p[2] - up, 0.0)
    return math.sqrt(dn * dn + de * de + du * du)


def main(argv=None) -> int:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Empty, String
    from px4_msgs.msg import VehicleCommand, VehicleLocalPosition, VehicleStatus

    from dtp_landing.landing_node import _px4_qos, _px4_topic

    class SafetyMonitor(Node):
        def __init__(self):
            super().__init__("safety_monitor")
            self.fence = [float(v) for v in self.declare_parameter("fence_ned", [0.0] * 5).value]
            self.enabled = any(self.fence)
            self.pos: Optional[list] = None
            self.vel = [0.0, 0.0, 0.0]
            self.armed = False
            self.state = "ok"
            self.abort_reason = ""
            self.kill_t: Optional[float] = None
            self.kill_latency: Optional[float] = None
            self.breach_t: Optional[float] = None
            self.create_subscription(VehicleLocalPosition,
                                     _px4_topic("/fmu/out/vehicle_local_position", VehicleLocalPosition),
                                     self.on_pos, _px4_qos())
            self.create_subscription(VehicleStatus, _px4_topic("/fmu/out/vehicle_status", VehicleStatus),
                                     self.on_status, _px4_qos())
            self.create_subscription(Empty, "/dtp/safety/kill", self.on_kill, 10)
            self.cmd_pub = self.create_publisher(
                VehicleCommand, _px4_topic("/fmu/in/vehicle_command", VehicleCommand), 10)
            self.abort_pub = self.create_publisher(String, "/dtp/safety/abort", 10)
            self.hb_pub = self.create_publisher(String, "/dtp/safety/heartbeat", 10)
            self.create_timer(0.05, self.tick)
            self.create_timer(0.5, lambda: self.hb_pub.publish(String(data=self.state)))

        def now(self) -> float:
            return self.get_clock().now().nanoseconds / 1e9

        def command(self, cmd: int, **p) -> None:
            m = VehicleCommand()
            m.timestamp = int(self.now() * 1e6)
            m.command = cmd
            for i in range(1, 8):
                setattr(m, f"param{i}", float(p.get(f"param{i}", 0.0)))
            m.target_system = m.target_component = m.source_system = 1
            m.source_component = 1
            m.from_external = True
            self.cmd_pub.publish(m)

        def on_pos(self, msg) -> None:
            self.pos = [msg.x, msg.y, msg.z]
            self.vel = [msg.vx, msg.vy, msg.vz]

        def on_status(self, msg) -> None:
            armed = msg.arming_state == VehicleStatus.ARMING_STATE_ARMED
            if self.kill_t is not None and self.kill_latency is None and not armed:
                self.kill_latency = self.now() - self.kill_t
                self.get_logger().info(f"SAFETY kill_latency_s {self.kill_latency:.3f}")
            self.armed = armed

        def on_kill(self, _msg) -> None:
            if self.kill_t is None:
                self.kill_t = self.now()
                self.state = "killed"
                self.get_logger().warn("SAFETY kill switch: force disarm")
                self.abort_pub.publish(String(data="kill switch"))
            # 21196 = force disarm even in flight
            self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=0.0, param2=21196.0)

        def tick(self) -> None:
            if self.state == "killed":
                if self.armed:
                    self.on_kill(None)
                return
            if not self.enabled or self.pos is None or not self.armed:
                return
            if self.state == "ok":
                pred = stop_point(self.pos, self.vel)
                if fence_violation(pred, self.fence) > 0.0:
                    self.state = "geofence"
                    self.breach_t = self.now()
                    self.get_logger().warn(f"SAFETY geofence: predicted stop {['%.2f' % v for v in pred]} "
                                           f"outside {self.fence}; holding, then landing")
            if self.state == "geofence":
                self.abort_pub.publish(String(data="geofence"))
                if self.now() - self.breach_t < 3.0:
                    self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=4.0, param3=3.0)
                else:
                    self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND, param4=math.nan, param5=math.nan,
                                 param6=math.nan, param7=math.nan)
                    self.state = "landing"
            elif self.state == "landing" and int(self.now() * 2) % 4 == 0:
                self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND, param4=math.nan, param5=math.nan,
                             param6=math.nan, param7=math.nan)

    rclpy.init(args=argv)
    node = SafetyMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):  # noqa: BLE001
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
