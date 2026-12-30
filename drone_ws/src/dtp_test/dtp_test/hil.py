"""Simulated-HIL profiles (Phase 2): what changes between SIL and a HIL bench.

The paper's HIL stage runs the landing software on the real companion computer
(a Jetson) wired to the flight controller while the world is simulated. Without
the hardware, this pipeline reproduces the effects that make HIL differ from
SIL, each one switchable and recorded with the result:

- compute: perception and landing nodes run under a Jetson-sized CPU and memory
  budget (``dtp_test.compute_cap``);
- link: the PX4 <-> companion uXRCE-DDS link gets one-way delay, jitter, loss
  and outages (``dtp_test.link_emulator``);
- camera: extra capture latency, frame drops, freezes and blackouts on the down
  camera (``dtp_test.sensor_faults``);
- autopilot faults: PX4's own failure injection (``SYS_FAILURE_EN``, the
  ``failure`` command) at chosen times, e.g. GPS loss during the search.

  ros2 run dtp_test run_scenario --map 0 --scenario 1 --version v3 --hil jetson_bench
  ros2 run dtp_test campaign run --versions v3 --hil jetson_bench
"""

from __future__ import annotations

import json
import os
from dataclasses import asdict, dataclass, field
from typing import List, Tuple

from dtp_test.link_emulator import LinkProfile


@dataclass
class CameraFaults:
    latency_ms: float = 0.0
    drop: float = 0.0
    freeze: List[Tuple[float, float]] = field(default_factory=list)
    blackout: List[Tuple[float, float]] = field(default_factory=list)

    @property
    def active(self) -> bool:
        return bool(self.latency_ms or self.drop or self.freeze or self.blackout)


@dataclass
class Px4Fault:
    at_s: float  # sim seconds after the flight starts
    unit: str  # gps, mag, baro, accel, gyro, battery, motor, ...
    kind: str  # off, stuck, garbage, wrong, slow, delayed, intermittent, ok
    instance: int = 0


@dataclass
class HilProfile:
    name: str = "sil"
    compute: str = "none"  # dtp_test.compute_cap.PROFILES key
    link: LinkProfile = field(default_factory=LinkProfile)
    camera: CameraFaults = field(default_factory=CameraFaults)
    px4_faults: List[Px4Fault] = field(default_factory=list)

    @property
    def link_active(self) -> bool:
        lp = self.link
        return bool(lp.delay_ms or lp.jitter_ms or lp.loss or lp.outages)

    def to_dict(self) -> dict:
        return asdict(self)

    @staticmethod
    def from_dict(d: dict) -> "HilProfile":
        cam = d.get("camera", {})
        return HilProfile(
            name=d.get("name", "custom"), compute=d.get("compute", "none"),
            link=LinkProfile.from_dict(d.get("link", {})),
            camera=CameraFaults(float(cam.get("latency_ms", 0)), float(cam.get("drop", 0)),
                                [tuple(w) for w in cam.get("freeze", [])],
                                [tuple(w) for w in cam.get("blackout", [])]),
            px4_faults=[Px4Fault(float(f["at_s"]), f["unit"], f["kind"], int(f.get("instance", 0)))
                        for f in d.get("px4_faults", [])])


# Presets. Numbers are typical, not measured on a specific bench: an Orin Nano
# companion on a 921600-baud serial or 100 Mbit Ethernet link to a Pixhawk, and
# a USB/CSI camera with 30-60 ms capture-to-userspace latency.
PRESETS = {
    "sil": HilProfile(),
    # Nominal HIL bench: the paper's HIL stage (SIL 84% -> HIL 72% for V3).
    "jetson_bench": HilProfile(
        name="jetson_bench", compute="orin_nano",
        link=LinkProfile(delay_ms=4.0, jitter_ms=2.0, loss=0.002),
        camera=CameraFaults(latency_ms=45.0, drop=0.02)),
    # Same bench on a bad day: busy link, flaky camera, a camera freeze mid-search.
    "jetson_degraded": HilProfile(
        name="jetson_degraded", compute="orin_nano",
        link=LinkProfile(delay_ms=25.0, jitter_ms=15.0, loss=0.02, outages=[(40.0, 1.5)]),
        camera=CameraFaults(latency_ms=90.0, drop=0.10, freeze=[(32.0, 2.0)])),
    # Autopilot fault injection on top of the nominal bench.
    "jetson_gps_loss": HilProfile(
        name="jetson_gps_loss", compute="orin_nano",
        link=LinkProfile(delay_ms=4.0, jitter_ms=2.0, loss=0.002),
        camera=CameraFaults(latency_ms=45.0, drop=0.02),
        px4_faults=[Px4Fault(30.0, "gps", "off"), Px4Fault(45.0, "gps", "ok")]),
}


def with_faults(base: HilProfile, faults: List[Px4Fault]) -> HilProfile:
    """``base`` (compute, link, camera) plus extra PX4 faults, e.g. a field flight's GPS dropout."""
    d = base.to_dict()
    d["px4_faults"] = d.get("px4_faults", []) + [asdict(f) for f in faults]
    if faults and base.name == "sil":
        d["name"] = "field"
    return HilProfile.from_dict(d)


def load_profile(name_or_path) -> HilProfile:
    if isinstance(name_or_path, HilProfile):
        return name_or_path
    if not name_or_path:
        return PRESETS["sil"]
    if name_or_path in PRESETS:
        return PRESETS[name_or_path]
    if os.path.exists(name_or_path):
        with open(name_or_path) as f:
            return HilProfile.from_dict(json.load(f))
    raise ValueError(f"unknown HIL profile {name_or_path!r}: use one of {sorted(PRESETS)} or a JSON file")
