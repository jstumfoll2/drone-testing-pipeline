"""Print one CSV row per landing run (for CI logs): python -m dtp_test.campaign_csv <results dir>."""

import csv
import sys

from dtp_test.campaign import load_results

FIELDS = ["name", "scenario", "version", "run", "adverse", "outcome", "detail", "landing_error_m",
          "min_clearance_m", "sim_s", "wall_s", "rtf", "detections", "plans", "fallbacks",
          "mission_log", "error"]


def main(path: str) -> None:
    w = csv.DictWriter(sys.stdout, FIELDS)
    w.writeheader()
    for r in load_results(path):
        s = r.get("score") or {}
        m = r.get("mission") or {}
        p = m.get("planner") or {}
        w.writerow({
            "name": r.get("name"), "scenario": r.get("scenario"), "version": r.get("version"),
            "run": r.get("run"), "adverse": r.get("adverse"), "outcome": s.get("outcome"),
            "detail": s.get("detail"),
            "landing_error_m": None if s.get("landing_error_m") is None else round(s["landing_error_m"], 3),
            "min_clearance_m": None if s.get("min_clearance_m") is None else round(s["min_clearance_m"], 2),
            "sim_s": r.get("sim_duration_s"), "wall_s": r.get("wall_duration_s"), "rtf": r.get("rtf"),
            "detections": m.get("detections"), "plans": p.get("plans"), "fallbacks": p.get("fallbacks"),
            "mission_log": " > ".join(e for _, e in m.get("log", [])), "error": r.get("error"),
        })


if __name__ == "__main__":
    main(sys.argv[1])
