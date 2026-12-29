"""UDP link emulator: delay, jitter, loss and outages between PX4 and the companion.

In simulated HIL the flight controller and the companion computer are separate
machines joined by a serial or Ethernet link. This proxy sits on that link (the
uXRCE-DDS UDP session between PX4 and the agent) and impairs it the way a real
link can: fixed latency, random jitter, random loss and scheduled outages. It
replaces ``tc netem``, which needs root and NET_ADMIN, so the same impairments
run unprivileged on a laptop and in CI.

  python3 -m dtp_test.link_emulator --listen 8888 --forward 8890 --delay-ms 20 --jitter-ms 5 --loss 0.01

PX4 keeps talking to 127.0.0.1:8888; start the agent on the forward port.
Packet order is kept per direction (a serial link does not reorder), so jitter
delays later packets behind earlier ones rather than swapping them.
"""

from __future__ import annotations

import argparse
import heapq
import json
import random
import select
import signal
import socket
import sys
import threading
import time
from dataclasses import asdict, dataclass, field
from typing import List, Optional, Tuple


@dataclass
class LinkProfile:
    delay_ms: float = 0.0
    jitter_ms: float = 0.0
    loss: float = 0.0  # independent per-packet drop probability
    outages: List[Tuple[float, float]] = field(default_factory=list)  # (start_s, duration_s) after start

    @staticmethod
    def from_dict(d: dict) -> "LinkProfile":
        return LinkProfile(float(d.get("delay_ms", 0)), float(d.get("jitter_ms", 0)), float(d.get("loss", 0)),
                           [tuple(o) for o in d.get("outages", [])])


@dataclass
class LinkStats:
    forwarded: int = 0
    dropped_loss: int = 0
    dropped_outage: int = 0
    delay_sum_ms: float = 0.0
    delay_max_ms: float = 0.0

    def to_dict(self) -> dict:
        d = asdict(self)
        d["mean_delay_ms"] = round(self.delay_sum_ms / self.forwarded, 2) if self.forwarded else 0.0
        d.pop("delay_sum_ms")
        d["delay_max_ms"] = round(self.delay_max_ms, 2)
        return d


class Impairment:
    """Decides, per packet, whether to drop it and when to deliver it (ROS-free, testable)."""

    def __init__(self, profile: LinkProfile, seed: int = 0, clock=time.monotonic):
        self.p = profile
        self.rng = random.Random(seed)
        self.clock = clock
        self.t0 = clock()
        self.last_due = {0: 0.0, 1: 0.0}
        self.stats = LinkStats()

    def in_outage(self, now: float) -> bool:
        t = now - self.t0
        return any(s <= t < s + d for s, d in self.p.outages)

    def schedule(self, direction: int, now: Optional[float] = None) -> Optional[float]:
        """Delivery time for a packet sent now in ``direction`` (0 up, 1 down), or None to drop."""
        now = self.clock() if now is None else now
        if self.in_outage(now):
            self.stats.dropped_outage += 1
            return None
        if self.p.loss > 0 and self.rng.random() < self.p.loss:
            self.stats.dropped_loss += 1
            return None
        delay = max(0.0, self.p.delay_ms + (self.rng.uniform(-1, 1) * self.p.jitter_ms if self.p.jitter_ms else 0.0))
        due = max(now + delay / 1000.0, self.last_due[direction])  # keep order
        self.last_due[direction] = due
        d_ms = (due - now) * 1000.0
        self.stats.forwarded += 1
        self.stats.delay_sum_ms += d_ms
        self.stats.delay_max_ms = max(self.stats.delay_max_ms, d_ms)
        return due


class LinkEmulator:
    def __init__(self, listen_port: int, forward_port: int, profile: LinkProfile, seed: int = 0,
                 host: str = "127.0.0.1"):
        self.imp = Impairment(profile, seed)
        self.front = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)  # PX4 side
        self.front.bind((host, listen_port))
        self.back = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)  # agent side
        self.back.bind((host, 0))
        self.agent = (host, forward_port)
        self.client: Optional[Tuple[str, int]] = None
        self.queue: list = []
        self.seq = 0
        self.running = True

    def _enqueue(self, direction: int, data: bytes) -> None:
        due = self.imp.schedule(direction)
        if due is not None:
            heapq.heappush(self.queue, (due, self.seq, direction, data))
            self.seq += 1

    def run(self) -> None:
        while self.running:
            timeout = 0.05
            if self.queue:
                timeout = max(0.0, min(timeout, self.queue[0][0] - time.monotonic()))
            r, _, _ = select.select([self.front, self.back], [], [], timeout)
            for s in r:
                data, addr = s.recvfrom(65535)
                if s is self.front:
                    self.client = addr
                    self._enqueue(0, data)
                elif self.client is not None:
                    self._enqueue(1, data)
            now = time.monotonic()
            while self.queue and self.queue[0][0] <= now:
                _, _, direction, data = heapq.heappop(self.queue)
                if direction == 0:
                    self.back.sendto(data, self.agent)
                else:
                    self.front.sendto(data, self.client)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--listen", type=int, default=8888)
    ap.add_argument("--forward", type=int, default=8890)
    ap.add_argument("--delay-ms", type=float, default=0.0)
    ap.add_argument("--jitter-ms", type=float, default=0.0)
    ap.add_argument("--loss", type=float, default=0.0)
    ap.add_argument("--outage", action="append", default=[], help="start_s:duration_s (repeatable)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--stats", help="write link statistics JSON here on exit")
    a = ap.parse_args(argv)
    prof = LinkProfile(a.delay_ms, a.jitter_ms, a.loss,
                       [tuple(float(x) for x in o.split(":")) for o in a.outage])
    emu = LinkEmulator(a.listen, a.forward, prof, a.seed)

    def stop(*_):
        emu.running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    print(f"[link] {a.listen} <-> {a.forward}: {asdict(prof)}", flush=True)
    t = threading.Thread(target=emu.run, daemon=True)
    t.start()
    while emu.running:
        time.sleep(0.2)
    t.join(1.0)
    st = emu.imp.stats.to_dict()
    print(f"[link] stats {json.dumps(st)}", flush=True)
    if a.stats:
        with open(a.stats, "w") as f:
            json.dump(st, f)
    return 0


if __name__ == "__main__":
    sys.exit(main())
