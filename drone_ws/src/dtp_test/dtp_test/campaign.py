"""SIL landing campaign: shard the scenario x version x run matrix, run it, aggregate.

  campaign run --shard 3 --of 20 --versions v1,v2,v3 --runs 1 --out results/landing
  campaign aggregate results/landing          # writes summary.json and summary.md
  campaign run --set regression --out results/regress && campaign check results/regress

The regression set is 8 fixed scenarios that separate the versions (most V1
flights collide, a few V2 flights collide, V3 lands all of them in the reference
campaign); ``check`` fails if a version drops below its floor.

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


# (map, scenario) pairs. Reference outcomes from the first CI campaign (V1/V2/V3):
# m00s00 C/S/S, m00s07 C/S/S, m01s04 S/C/S, m02s03 S/S/S, m03s05 C/S/S,
# m06s09 C/C/S, m07s02 C/C/S, m08s05 C/S/S  ->  V1 2/8, V2 5/8, V3 8/8.
REGRESSION_SET = [(0, 0), (0, 7), (1, 4), (2, 3), (3, 5), (6, 9), (7, 2), (8, 5)]
# Floors leave one flight of margin for run-to-run variation (wind gusts, timing).
REGRESSION_FLOORS = {"v2": {"min_success": 4}, "v3": {"min_success": 7, "max_collision": 1}}


# HIL latency budget, p95 per run (docs/HIL.md): camera capture -> landing node,
# and the landing node's control period (10 Hz nominal).
LATENCY_BUDGET_MS = {"detection_age_ms": 200.0, "control_period_ms": 150.0}


def jobs(maps: int, spm: int, versions: List[str], runs: int, scenario_set: str = "full"):
    if scenario_set == "indoor":  # maps = warehouse layouts, every indoor test case in each
        from dtp_test.indoor import INDOOR_TESTS
        pairs = [(m, s) for m in range(maps) for s in range(len(INDOOR_TESTS))]
    else:
        pairs = (REGRESSION_SET if scenario_set == "regression"
                 else [(m, s) for m in range(maps) for s in range(spm)])
    return [(m, s, v, r) for m, s in pairs for r in range(runs) for v in versions]


def cmd_run(a) -> int:
    from dtp_test.run_scenario import run
    from dtp_test.worldgen import generate_scenario

    all_jobs = jobs(a.maps, a.spm, a.versions.split(","), a.runs, a.set)
    mine = all_jobs[a.shard::a.of]
    print(f"[dtp] shard {a.shard}/{a.of}: {len(mine)} of {len(all_jobs)} runs", flush=True)
    failures = 0
    for (m, s, v, r) in mine:
        hil = a.hil
        if a.set == "indoor":
            from dtp_test.indoor import INDOOR_TESTS, generate_indoor_scenario
            spec = generate_indoor_scenario(m, INDOOR_TESTS[s])
        elif a.set == "field":  # maps = sites (0 open, 1 cluttered), spm = flights per site
            from dtp_test.field import generate_field_scenario
            from dtp_test.hil import load_profile, with_faults
            spec, fp = generate_field_scenario(m % 2, s)
            hil = with_faults(load_profile(a.hil), fp.px4_faults)
        else:
            spec = generate_scenario(m, s)
        out = os.path.join(a.out, f"{spec.name}_{v}_r{r}.json")
        if os.path.exists(out) and not a.force:
            continue
        for attempt in range(2):  # retry infrastructure errors once
            res = run(spec, v, r, a.out, a.px4_dir, a.timeout, False, a.record, hil, a.detector)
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
    lat = defaultdict(lambda: defaultdict(list))
    indoor = defaultdict(lambda: defaultdict(lambda: [0, 0]))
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
        if "indoor" in r:
            cell = indoor[v][r["indoor"]["test"]]
            cell[0] += int(r["indoor"]["passed"])
            cell[1] += 1
        for key, st in (m.get("latency") or {}).items():
            if st:
                lat[v][key].append(st["p95"])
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
        if indoor[v]:
            s["indoor_tests"] = {t: {"passed": p, "runs": n} for t, (p, n) in sorted(indoor[v].items())}
        if lat[v]:
            # median over runs of each run's p95, against the HIL latency budget (docs/HIL.md)
            s["latency_p95_ms"] = {k: sorted(x)[len(x) // 2] for k, x in lat[v].items()}
            s["latency_budget_ok"] = all(s["latency_p95_ms"].get(k, 0) <= b for k, b in LATENCY_BUDGET_MS.items())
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
        if s.get("indoor_tests"):
            lines.append("  Indoor tests: " + ", ".join(
                f"{t} {x['passed']}/{x['runs']}" for t, x in s["indoor_tests"].items()))
    return "\n".join(lines) + "\n"


def cmd_aggregate(a) -> int:
    results = load_results(a.path)
    summary = aggregate(results)
    md = markdown(summary)
    if any(r.get("scenario", "").startswith("f") for r in results):
        from dtp_test.field import field_report
        for v in summary:
            summary[v]["field"] = field_report([r for r in results if r.get("version") == v])
            md += f"\n**{v.upper()} field distributions**\n\n```\n{json.dumps(summary[v]['field'], indent=1)}\n```\n"
    with open(os.path.join(a.path, "summary.json"), "w") as f:
        json.dump(summary, f, indent=1)
    with open(os.path.join(a.path, "summary.md"), "w") as f:
        f.write(md)
    print(md)
    return 0


def check_regression(summary: dict, floors: dict = REGRESSION_FLOORS) -> List[str]:
    """Return the list of floor violations (empty = pass)."""
    problems = []
    for v, f in floors.items():
        s = summary.get(v)
        if s is None:
            problems.append(f"{v}: no results")
            continue
        succ = round(s["success_pct"] * s["runs"] / 100)
        coll = round(s["collision_pct"] * s["runs"] / 100)
        runs_per = max(1, s["runs"] // len(REGRESSION_SET))
        if "min_success" in f and succ < f["min_success"] * runs_per:
            problems.append(f"{v}: {succ}/{s['runs']} successes, floor {f['min_success'] * runs_per}")
        if "max_collision" in f and coll > f["max_collision"] * runs_per:
            problems.append(f"{v}: {coll} collisions, ceiling {f['max_collision'] * runs_per}")
        if s.get("infra_errors"):
            problems.append(f"{v}: {s['infra_errors']} runs failed for infrastructure reasons")
    return problems


def cmd_check(a) -> int:
    summary = aggregate(load_results(a.path))
    print(markdown(summary))
    problems = check_regression(summary)
    for p in problems:
        print(f"[dtp] REGRESSION: {p}")
    print("[dtp] regression check " + ("FAILED" if problems else "passed"))
    return 1 if problems else 0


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
    r.add_argument("--record", nargs="?", const="state", default="", choices=["", "state", "images"],
                   help="record an MCAP flight bag per run")
    r.add_argument("--detector", default="aruco", choices=["aruco", "learned"],
                   help="marker detector; aruco is the baseline the campaigns and floors use")
    r.add_argument("--hil", default="", help="simulated-HIL profile (preset or JSON); empty = SIL")
    r.add_argument("--set", default="full", choices=["full", "regression", "indoor", "field"],
                   help="regression = the 8 fixed scenarios checked on landing-code PRs; "
                        "indoor = --maps warehouse layouts x the 5 indoor tests (Phase 3)")
    r.add_argument("--px4-dir", default=os.path.expanduser(os.environ.get("PX4_DIR", "~/PX4-Autopilot")))
    g = sub.add_parser("aggregate")
    g.add_argument("path")
    c = sub.add_parser("check", help="aggregate and enforce the regression floors")
    c.add_argument("path")
    a = ap.parse_args(argv)
    if a.cmd == "run":
        os.makedirs(a.out, exist_ok=True)
        return cmd_run(a)
    if a.cmd == "check":
        return cmd_check(a)
    return cmd_aggregate(a)


if __name__ == "__main__":
    sys.exit(main())
