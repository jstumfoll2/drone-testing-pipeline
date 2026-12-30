"""Motion-capture emulator: Gazebo ground truth -> PX4 external vision (indoor, no GPS).

Indoors there is no GPS; the paper's indoor stage flies in a motion-capture
volume. This node plays the mocap system: it reads the vehicle's true pose from
Gazebo, adds mocap-like noise and latency, and publishes it to PX4 as
``/fmu/in/vehicle_visual_odometry`` (px4_msgs/VehicleOdometry, NED / FRD), which
EKF2 fuses when ``EKF2_EV_CTRL`` is set and GPS fusion is off. On real hardware
the same topic is fed by a Vicon/OptiTrack bridge or a VIO camera.

  ros2 run dtp_test mocap_bridge --ros-args -p world:=dtp_indoor_m0s0 -p model:=dtp_x500_0

Timestamps: the uXRCE-DDS client shifts every outgoing PX4 timestamp by its
time-sync offset and shifts incoming ones back, so samples are stamped with the
newest timestamp seen on a PX4 output topic (vehicle_attitude, ~100 Hz). That
stays right in lockstep SITL at any real-time factor, where wall-clock stamps
drift away from PX4's simulated clock.
"""

from __future__ import annotations

import math
import random
import sys
import threading

import numpy as np

# ENU world -> NED world, FLU body -> FRD body
_ENU_TO_NED = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
_FLU_TO_FRD = np.diag([1.0, -1.0, -1.0])


def quat_to_matrix(w, x, y, z) -> np.ndarray:
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def matrix_to_quat(m: np.ndarray):
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = 2.0 * math.sqrt(tr + 1.0)
        q = (0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s)
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = 2.0 * math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2])
        q = ((m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s)
    elif m[1, 1] > m[2, 2]:
        s = 2.0 * math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2])
        q = ((m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s)
    else:
        s = 2.0 * math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1])
        q = ((m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s)
    q = np.array(q)
    q /= np.linalg.norm(q)
    return q if q[0] >= 0 else -q


def enu_flu_to_ned_frd(pos_enu, q_wxyz_enu_flu):
    """Pose of a FLU body in an ENU world -> (position NED, quaternion wxyz of FRD body in NED)."""
    p = _ENU_TO_NED @ np.asarray(pos_enu, dtype=float)
    r = _ENU_TO_NED @ quat_to_matrix(*q_wxyz_enu_flu) @ _FLU_TO_FRD
    return p, matrix_to_quat(r)


def main(argv=None) -> int:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from px4_msgs.msg import VehicleAttitude, VehicleOdometry

    from dtp_landing.landing_node import _px4_qos, _px4_topic

    class MocapBridge(Node):
        def __init__(self):
            super().__init__("mocap_bridge")
            p = self.declare_parameter
            self.world = str(p("world", "default").value)
            self.model = str(p("model", "dtp_x500_0").value)
            self.rate = float(p("rate_hz", 50.0).value)
            self.pos_std = float(p("pos_noise_m", 0.005).value)
            self.yaw_std = math.radians(float(p("yaw_noise_deg", 0.3).value))
            self.dropout = [float(v) for v in p("dropout", [0.0, 0.0]).value]  # [start_s, dur_s] sim
            topic = str(p("topic", "/fmu/in/vehicle_visual_odometry").value)
            qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=5)
            self.pub = self.create_publisher(VehicleOdometry, topic, qos)
            self.rng = random.Random(0)
            self.lock = threading.Lock()
            self.last_sample = -1.0
            self.t0 = None
            self.sent = 0
            self.px4_stamp = 0
            self.create_subscription(VehicleAttitude, _px4_topic("/fmu/out/vehicle_attitude", VehicleAttitude),
                                     self.on_att, _px4_qos())
            from gz.msgs10.pose_v_pb2 import Pose_V
            from gz.transport13 import Node as GzNode
            self.gz = GzNode()
            self.gz.subscribe(Pose_V, f"/world/{self.world}/dynamic_pose/info", self.on_poses)
            self.create_timer(10.0, lambda: self.get_logger().info(f"MOCAP sent {self.sent}"),
                              clock=rclpy.clock.Clock())

        def on_att(self, msg):
            with self.lock:
                self.px4_stamp = max(self.px4_stamp, int(msg.timestamp))

        def on_poses(self, msg):
            now = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9  # sim time
            self.t0 = now if self.t0 is None else self.t0
            if now - self.last_sample < 1.0 / self.rate - 1e-4 or self.px4_stamp == 0:
                return
            if self.dropout[1] > 0 and self.dropout[0] <= now - self.t0 < sum(self.dropout):
                return
            for ps in msg.pose:
                if ps.name != self.model:
                    continue
                o = ps.orientation
                pos, q = enu_flu_to_ned_frd((ps.position.x, ps.position.y, ps.position.z), (o.w, o.x, o.y, o.z))
                pos = pos + np.array([self.rng.gauss(0, self.pos_std) for _ in range(3)])
                if self.yaw_std:
                    dy = self.rng.gauss(0, self.yaw_std)
                    rz = np.array([[math.cos(dy), -math.sin(dy), 0], [math.sin(dy), math.cos(dy), 0], [0, 0, 1]])
                    q = matrix_to_quat(rz @ quat_to_matrix(*q))
                self.last_sample = now
                with self.lock:
                    t_us = self.px4_stamp
                m = VehicleOdometry()
                m.timestamp = t_us
                m.timestamp_sample = t_us
                m.pose_frame = VehicleOdometry.POSE_FRAME_NED
                m.position = [float(v) for v in pos]
                m.q = [float(v) for v in q]
                m.velocity_frame = VehicleOdometry.VELOCITY_FRAME_NED
                m.velocity = [math.nan] * 3
                m.angular_velocity = [math.nan] * 3
                m.position_variance = [self.pos_std ** 2 + 1e-4] * 3
                m.orientation_variance = [self.yaw_std ** 2 + 1e-4] * 3
                m.velocity_variance = [math.nan] * 3
                m.quality = 100
                self.pub.publish(m)
                self.sent += 1
                return

    rclpy.init(args=argv)
    node = MocapBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):  # noqa: BLE001
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
