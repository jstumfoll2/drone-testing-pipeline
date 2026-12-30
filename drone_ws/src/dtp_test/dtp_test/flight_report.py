"""Summarise a recorded flight bag (MCAP or sqlite) from ``run_scenario --record``.

  ros2 run dtp_test flight_report runs/<name>/bag            # text summary
  ros2 run dtp_test flight_report runs/<name>/bag --csv out.csv --json out.json

Reports the landing state timeline, the result the landing node published,
detection counts and rate, the PX4 arming/nav-state changes and failsafes,
setpoint tracking error and the flown path, all from the recording alone, so a
flight can be reviewed later without re-running it (the paper's data logging
and post-flight analysis step).
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from collections import Counter
from typing import Dict, List, Optional


def read_bag(path: str):
    """Yield (topic, msg, t_ns) for every message in the bag."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    storage = "mcap" if not path.endswith(".db3") else "sqlite3"
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    classes: Dict[str, type] = {}
    while reader.has_next():
        topic, data, t = reader.read_next()
        if topic not in classes:
            classes[topic] = get_message(types[topic])
        yield topic, deserialize_message(data, classes[topic]), t


def _base(topic: str) -> str:
    """'/fmu/out/vehicle_status_v1' -> 'vehicle_status'."""
    name = topic.rsplit("/", 1)[-1]
    head, _, tail = name.rpartition("_v")
    return head if tail.isdigit() and head else name


def summarise(messages) -> dict:
    states: List[tuple] = []
    result: Optional[dict] = None
    n_det = n_det_msgs = 0
    nav, arming, failsafe = [], [], []
    path: List[tuple] = []
    last_sp = None
    track_err: List[float] = []
    t0 = None
    topics = Counter()
    for topic, msg, t in messages:
        t0 = t if t0 is None else t0
        ts = (t - t0) / 1e9
        topics[topic] += 1
        base = _base(topic)
        if topic == "/dtp/landing/state":
            if not states or states[-1][1] != msg.data:
                states.append((round(ts, 2), msg.data))
        elif topic == "/dtp/landing/result":
            try:
                result = json.loads(msg.data)
            except (ValueError, AttributeError):
                result = {"raw": str(msg.data)}
        elif topic == "/dtp/marker/detections":
            n_det_msgs += 1
            n_det += len(msg.poses)
        elif base == "vehicle_status":
            if not nav or nav[-1][1] != msg.nav_state:
                nav.append((round(ts, 2), int(msg.nav_state)))
            if not arming or arming[-1][1] != msg.arming_state:
                arming.append((round(ts, 2), int(msg.arming_state)))
            fs = bool(getattr(msg, "failsafe", False))
            if (not failsafe and fs) or (failsafe and failsafe[-1][1] != fs):
                failsafe.append((round(ts, 2), fs))
        elif base == "trajectory_setpoint":
            last_sp = list(msg.position)
        elif base == "vehicle_local_position":
            path.append((ts, msg.x, msg.y, msg.z))
            if last_sp is not None and all(math.isfinite(v) for v in last_sp):
                track_err.append(math.dist(last_sp, (msg.x, msg.y, msg.z)))
    dur = (path[-1][0] - path[0][0]) if len(path) > 1 else 0.0
    length = sum(math.dist(a[1:], b[1:]) for a, b in zip(path, path[1:]))
    track_err.sort()
    return {
        "duration_s": round(dur, 1),
        "path_length_m": round(length, 1),
        "states": states,
        "result": result,
        "detections": {"messages": n_det_msgs, "markers": n_det,
                       "rate_hz": round(n_det_msgs / dur, 2) if dur else 0.0},
        "px4": {"nav_state_changes": nav, "arming_changes": arming, "failsafe_changes": failsafe},
        "setpoint_tracking_m": ({"median": round(track_err[len(track_err) // 2], 2),
                                 "p95": round(track_err[int(0.95 * (len(track_err) - 1))], 2)}
                                if track_err else None),
        "topics": dict(topics),
        "_path": path,
    }


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag")
    ap.add_argument("--csv", help="write the flown path (t, x, y, z in PX4 NED) to this CSV")
    ap.add_argument("--json", help="write the summary to this JSON file")
    a = ap.parse_args(argv)
    s = summarise(read_bag(a.bag))
    path = s.pop("_path")
    if a.csv:
        with open(a.csv, "w") as f:
            f.write("t,x_ned,y_ned,z_ned\n")
            for row in path:
                f.write(",".join(f"{v:.3f}" for v in row) + "\n")
    if a.json:
        with open(a.json, "w") as f:
            json.dump(s, f, indent=1)
    print(f"flight: {s['duration_s']} s, {s['path_length_m']} m flown")
    print("landing states: " + " -> ".join(f"{st}@{t:.0f}s" for t, st in s["states"]))
    r = s["result"] or {}
    print(f"result: mission_ok={r.get('mission_ok')} state={r.get('final_state')} reason={r.get('failure_reason')}")
    d = s["detections"]
    print(f"detections: {d['messages']} frames with markers ({d['rate_hz']} Hz), {d['markers']} markers")
    if s["setpoint_tracking_m"]:
        print(f"distance to position setpoint (includes the planned lead): median {s['setpoint_tracking_m']['median']} m, "
              f"p95 {s['setpoint_tracking_m']['p95']} m")
    if s["px4"]["failsafe_changes"]:
        print(f"PX4 failsafe changes: {s['px4']['failsafe_changes']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
