"""Camera fault and latency injector (ROS 2 node) for simulated HIL.

Relays an image topic and impairs it like a real camera pipeline on a
companion computer can: extra capture-to-delivery latency, random frame drops,
and scheduled freezes (the last frame repeats, as a stuck driver does) or
blackouts (frames go dark, as on lens cover or auto-exposure failure).

  ros2 run dtp_test sensor_faults --ros-args -p latency_ms:=60 -p drop:=0.05 \
      -p freeze:="[30.0, 3.0]" -r in:=/dtp/cam_down/image_raw -r out:=/dtp/cam_down/image_hil

``blackout_on_state`` (e.g. "descent") with ``blackout_after_s`` and
``blackout_dur_s`` darkens the camera relative to the landing system entering
that state (``/dtp/landing/state``): the marker-loss tests use it.

Window parameters are flat lists [start_s, duration_s, start_s, duration_s, ...]
in sim seconds from the first frame. Timestamps are kept, so downstream latency
measurements see the injected delay.
"""

from __future__ import annotations

import collections
import json
import random
import sys
from typing import List, Sequence, Tuple


def windows(flat: Sequence[float]) -> List[Tuple[float, float]]:
    return [(float(flat[i]), float(flat[i + 1])) for i in range(0, len(flat) - 1, 2)]


class FaultModel:
    """ROS-free decision logic: what to do with a frame at time t since the first frame."""

    def __init__(self, drop: float = 0.0, freeze=(), blackout=(), seed: int = 0):
        self.drop = drop
        self.freeze = list(freeze)
        self.blackout = list(blackout)
        self.rng = random.Random(seed)
        self.counts = collections.Counter()

    @staticmethod
    def _inside(t: float, wins) -> bool:
        return any(s <= t < s + d for s, d in wins)

    def action(self, t: float) -> str:
        """'pass', 'drop', 'freeze' (repeat last good frame) or 'black'."""
        if self._inside(t, self.freeze):
            a = "freeze"
        elif self._inside(t, self.blackout):
            a = "black"
        elif self.drop > 0 and self.rng.random() < self.drop:
            a = "drop"
        else:
            a = "pass"
        self.counts[a] += 1
        return a


def main(argv=None) -> int:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import String

    class SensorFaults(Node):
        def __init__(self):
            super().__init__("sensor_faults")
            p = self.declare_parameter
            self.latency = float(p("latency_ms", 0.0).value) / 1000.0
            self.model = FaultModel(float(p("drop", 0.0).value), windows(p("freeze", [0.0, 0.0]).value),
                                    windows(p("blackout", [0.0, 0.0]).value), int(p("seed", 0).value))
            self.pub = self.create_publisher(Image, "out", qos_profile_sensor_data)
            self.create_subscription(Image, "in", self.on_image, qos_profile_sensor_data)
            self.queue: collections.deque = collections.deque()
            self.t0 = None
            self.last_good = None
            self.create_timer(0.005, self.flush)
            self.create_timer(10.0, self.report)
            self.on_state = str(p("blackout_on_state", "").value)
            self.state_after = float(p("blackout_after_s", 0.0).value)
            self.state_dur = float(p("blackout_dur_s", 0.0).value)
            if self.on_state:
                self.create_subscription(String, "/dtp/landing/state", self.on_landing_state, 10)

        def on_landing_state(self, msg) -> None:
            if msg.data == self.on_state and self.t0 is not None:
                start = self.now() - self.t0 + self.state_after
                self.model.blackout.append((start, self.state_dur))
                self.get_logger().info(f"FAULTS blackout scheduled at +{start:.1f}s for {self.state_dur}s "
                                       f"(state {msg.data})")
                self.on_state = ""  # once

        def now(self) -> float:
            return self.get_clock().now().nanoseconds / 1e9

        def on_image(self, msg: Image) -> None:
            t = self.now()
            self.t0 = t if self.t0 is None else self.t0
            a = self.model.action(t - self.t0)
            if a == "drop":
                return
            if a == "freeze" and self.last_good is not None:
                out = Image()
                out.header = msg.header  # new stamp, stale content
                out.height, out.width, out.encoding = self.last_good.height, self.last_good.width, self.last_good.encoding
                out.is_bigendian, out.step, out.data = self.last_good.is_bigendian, self.last_good.step, self.last_good.data
                msg = out
            elif a == "black":
                msg.data = bytes(len(msg.data))
            else:
                self.last_good = msg
            self.queue.append((t + self.latency, msg))

        def flush(self) -> None:
            now = self.now()
            while self.queue and self.queue[0][0] <= now:
                self.pub.publish(self.queue.popleft()[1])

        def report(self) -> None:
            self.get_logger().info(f"FAULTS {json.dumps(dict(self.model.counts))}")

    rclpy.init(args=argv)
    node = SensorFaults()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):  # noqa: BLE001 - shutdown on SIGINT
        pass
    node.report()
    return 0


if __name__ == "__main__":
    sys.exit(main())
