"""SIL landing campaign: shard the scenario x version x run matrix, run it, aggregate.

  campaign run --shard 3 --of 20 --versions v1,v2,v3 --runs 1 --out results/landing
  campaign aggregate results/landing          # writes summary.json and summary.md

Default campaign mirrors arXiv 2505.12176: 10 maps x 10 scenarios (half adverse),
each flown by every version ``--runs`` times.
"""

from __future__ import annotations

import argparse
import glob
import json
import os
import re
import sys
from collections import defaultdict
from typing import Dict, List, Optional

from dtp_test.scoring import summarise

# Companion paper (arXiv 2505.12176) Table I, SIL in AirSim.
PAPER_SIL = {
    "v1": {"success_pct": 24.67, "collision_pct": 71.33, "poor_landing_pct": 4.00},
    "v2": {"success_pct": 42.00, "collision_pct": 48.67, "poor_landing_pct": 9.34},
    "v3": {"success_pct": 84.00, "collision_pct": 3.33, "poor_landing_pct": 12.67},
}


def jobs(maps: int, spm: int, versions: List[str], runs: int):
    return [(m, s, v, r) for m in range(maps) for s in range(spm) for r in range(runs) for v in versions]


def cmd_run(a) -> int:
    from dtp_test.run_scenario import run
    from dtp_test.worldgen import generate_scenario

    all_jobs = jobs(a.maps, a.spm, a.versions.split(","), a.runs)
    mine = all_jobs[a.shard::a.of]
    print(f"[dtp] shard {a.shard}/{a.of}: {len(mine)} of {len(all_jobs)} runs", flush=True)
    failures = 0
    for (m, s, v, r) in mine:
        spec = generate_scenario(m, s)
        out = os.path.join(a.out, f"{spec.name}_{v}_r{r}.json")
        if os.path.exists(out) and not a.force:
            continue
        for attempt in range(2):  # retry infrastructure errors once
            res = run(spec, v, r, a.out, a.px4_dir, a.timeout, False)
            if "error" not in res:
                break
        sc = res.get("score", {})
        print(f"[dtp] {res['name']}: {sc.get('outcome', 'ERROR')} ({sc.get('detail', res.get('error'))}) "
              f"sim={res.get('sim_duration_s')}s wall={res.get('wall_duration_s')}s rtf={res.get('rtf')}",
              flush=True)
        failures += "error" in res
    return 0 if failures == 0 else 2


def load_results(path: str) -> List[dict]:
    out = []
    for f in sorted(glob.glob(os.path.join(path, "**", "*.json"), recursive=True)):
        if os.path.basename(f).startswith("summary") or "/runs/" in f:
            continue
        with open(f) as fh:
            try:
                d = json.load(fh)
            except json.JSONDecodeError:
                continue
        if "version" in d and "scenario" in d:
            out.append(d)
    return out


def aggregate(results: List[dict]) -> dict:
    by_v: Dict[str, List[dict]] = defaultdict(list)
    by_v_cond: Dict[str, Dict[str, List[dict]]] = defaultdict(lambda: defaultdict(list))
    details: Dict[str, Dict[str, int]] = defaultdict(lambda: defaultdict(int))
    errors = defaultdict(int)
    det_fn = defaultdict(lambda: [0, 0])
    for r in results:
        v = r["version"]
        if "error" in r or "score" not in r:
            errors[v] += 1
            continue
        sc = r["score"]
        by_v[v].append(sc)
        by_v_cond[v]["adverse" if r.get("adverse") else "normal"].append(sc)
        details[v][f"{sc['outcome']}: {re.sub(r'obstacle [0-9]+ ', '', sc['detail'])}"] += 1
        m = r.get("mission") or {}
        # Detection false negative: the vehicle reached the search area but never validated a marker.
        log = " ".join(e for _, e in m.get("log", []))
        if "search" in log:
            det_fn[v][1] += 1
            if "descent" not in log:
                det_fn[v][0] += 1
    summary = {}
    for v in sorted(by_v):
        s = summarise(by_v[v])
        s["by_condition"] = {c: summarise(lst) for c, lst in sorted(by_v_cond[v].items())}
        s["outcome_details"] = dict(sorted(details[v].items()))
        s["infra_errors"] = errors[v]
        fn, n = det_fn[v]
        s["detection_fn_pct"] = round(100.0 * fn / n, 2) if n else None
        s["paper"] = PAPER_SIL.get(v)
        summary[v] = s
    return summary


def markdown(summary: dict) -> str:
    lines = ["| Version | Runs | Success % (paper) | Collision % (paper) | Poor landing % (paper) | Mean error on success |",
             "|---|---|---|---|---|---|"]
    for v, s in summary.items():
        p = s.get("paper") or {}
        err = s.get("mean_success_error_m")
        lines.append(
            f"| {v.upper()} | {s['runs']} | {s['success_pct']} ({p.get('success_pct', '-')}) | "
            f"{s['collision_pct']} ({p.get('collision_pct', '-')}) | "
            f"{s['poor_landing_pct']} ({p.get('poor_landing_pct', '-')}) | "
            f"{'-' if err is None else f'{err * 100:.0f} cm'} |")
    lines.append("")
    for v, s in summary.items():
        lines.append(f"**{v.upper()}** by condition: " + ", ".join(
            f"{c} {x['success_pct']}% success / {x['collision_pct']}% collision (n={x['runs']})"
            for c, x in s["by_condition"].items()))
        lines.append("  Outcomes: " + "; ".join(f"{k} x{n}" for k, n in s["outcome_details"].items()))
    return "\n".join(lines) + "\n"


def cmd_aggregate(a) -> int:
    results = load_results(a.path)
    summary = aggregate(results)
    with open(os.path.join(a.path, "summary.json"), "w") as f:
        json.dump(summary, f, indent=1)
    md = markdown(summary)
    with open(os.path.join(a.path, "summary.md"), "w") as f:
        f.write(md)
    print(md)
    return 0


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("--maps", type=int, default=10)
    r.add_argument("--spm", type=int, default=10, help="scenarios per map")
    r.add_argument("--versions", default="v1,v2,v3")
    r.add_argument("--runs", type=int, default=1)
    r.add_argument("--shard", type=int, default=0)
    r.add_argument("--of", type=int, default=1)
    r.add_argument("--out", default="results/landing")
    r.add_argument("--timeout", type=float, default=240.0)
    r.add_argument("--force", action="store_true")
    r.add_argument("--px4-dir", default=os.path.expanduser(os.environ.get("PX4_DIR", "~/PX4-Autopilot")))
    g = sub.add_parser("aggregate")
    g.add_argument("path")
    a = ap.parse_args(argv)
    if a.cmd == "run":
        os.makedirs(a.out, exist_ok=True)
        return cmd_run(a)
    return cmd_aggregate(a)


if __name__ == "__main__":
    sys.exit(main())
