"""Simulated in-field testing (Phase 4): randomised outdoor flights.

The paper's last stage flies the vehicle outdoors and reports how landing
error and success spread over real conditions. Without a vehicle, this module
draws each flight's conditions at random, flies them in simulation, and the
campaign reports distributions binned by each factor instead of one number.

Factors per flight (seeded by site and index, so a flight is reproducible):
  site          0 = open field (no obstacles), 1 = cluttered site (the
                SIL campaign's obstacle layouts)
  wind          mean 0-10 m/s from any direction, gusts 0-4 m/s
  light         sun elevation 8-80 deg, intensity and ambient level
  camera noise  0-0.03 (Gaussian, image units)
  GPS error     landing-site estimate 1-8 m off (consumer GNSS plus survey error)
  GPS dropout   in 30% of flights, PX4's GPS is switched off for 5-15 s
                during the transit or search (PX4 failure injection)
  altitude      cruise 10-12 m (the paper's altitude cap)

  ros2 run dtp_test run_scenario --field 0 --site 1 --version v3
  ros2 run dtp_test campaign run --set field --maps 2 --spm 75 --versions v3
"""

from __future__ import annotations

import math
from typing import Dict, Tuple

import numpy as np

from dtp_test.hil import HilProfile, Px4Fault
from dtp_test.worldgen import ScenarioSpec, Weather, generate_scenario

SITES = ["open", "cluttered"]
WIND_BINS = [(0.0, 3.0), (3.0, 6.0), (6.0, 10.01)]
GPS_BINS = [(0.0, 3.0), (3.0, 5.0), (5.0, 8.01)]


def generate_field_scenario(site: int, idx: int, base_seed: int = 4400) -> Tuple[ScenarioSpec, HilProfile]:
    """One randomised outdoor flight: the scenario and its GPS-dropout fault profile."""
    if site not in (0, 1):
        raise ValueError(f"site must be 0 (open) or 1 (cluttered), got {site}")
    rng = np.random.default_rng([base_seed, site, idx])
    spec = generate_scenario(idx % 10, 1000 + idx, adverse=False, base_seed=base_seed + site)
    spec.name = f"f{site}s{idx:03d}"
    if site == 0:
        spec.obstacles = []

    tx, ty = spec.target.x, spec.target.y
    err = float(rng.uniform(1.0, 8.0))
    a = float(rng.uniform(0, 2 * math.pi))
    spec.gps_estimate = (tx + err * math.cos(a), ty + err * math.sin(a))

    wind = float(rng.uniform(0.0, 10.0))
    spec.weather = Weather(
        adverse=wind > 6.0,
        wind_mps=wind, wind_dir_rad=float(rng.uniform(0, 2 * math.pi)),
        gust_mps=float(rng.uniform(0.0, 4.0)),
        sun_elevation_deg=float(rng.uniform(8.0, 80.0)), sun_azimuth_deg=float(rng.uniform(0, 360)),
        sun_intensity=float(rng.uniform(0.5, 1.2)), ambient=float(rng.uniform(0.15, 0.5)),
        camera_noise_std=float(rng.uniform(0.0, 0.03)))
    spec.cruise_alt_m = float(rng.uniform(10.0, 12.0))

    faults = []
    if rng.random() < 0.3:
        t0 = float(rng.uniform(15.0, 40.0))
        dur = float(rng.uniform(5.0, 15.0))
        faults = [Px4Fault(t0, "gps", "off"), Px4Fault(t0 + dur, "gps", "ok")]
    return spec, HilProfile(name="field", px4_faults=faults)


def factors(result: dict) -> Dict[str, float]:
    """The drawn conditions of a finished field run, for binning."""
    spec = result.get("spec", {})
    w = spec.get("weather", {})
    t = spec.get("target", {})
    g = spec.get("gps_estimate", [t.get("x", 0.0), t.get("y", 0.0)])
    faults = (result.get("hil") or {}).get("px4_faults", [])
    off = [f for f in faults if f.get("kind") == "off"]
    ok = [f for f in faults if f.get("kind") == "ok"]
    return {
        "site": SITES[0] if not spec.get("obstacles") else SITES[1],
        "wind_mps": float(w.get("wind_mps", 0.0)),
        "gust_mps": float(w.get("gust_mps", 0.0)),
        "sun_elevation_deg": float(w.get("sun_elevation_deg", 60.0)),
        "gps_error_m": math.hypot(g[0] - t.get("x", 0.0), g[1] - t.get("y", 0.0)),
        "gps_dropout_s": (ok[0]["at_s"] - off[0]["at_s"]) if off and ok else 0.0,
    }


def _pct(vals, q):
    if not vals:
        return None
    s = sorted(vals)
    return round(s[min(len(s) - 1, int(q * len(s)))], 3)


def _cell(runs):
    n = len(runs)
    ok = [r for r in runs if r.get("score", {}).get("outcome") == "success"]
    errs = [r["score"]["landing_error_m"] for r in runs
            if r.get("score", {}).get("landed") and r["score"].get("landing_error_m") is not None]
    return {"runs": n, "success_pct": round(100 * len(ok) / n, 1) if n else None,
            "landing_error_m": {"p50": _pct(errs, 0.5), "p90": _pct(errs, 0.9), "max": _pct(errs, 1.0)}}


def field_report(results) -> dict:
    """Success and landing-error distribution, overall and binned by each factor."""
    rs = [r for r in results if "error" not in r and r.get("scenario", "").startswith("f")]
    out = {"overall": _cell(rs), "by_site": {}, "by_wind_mps": {}, "by_gps_error_m": {}, "by_gps_dropout": {}}
    fs = [(r, factors(r)) for r in rs]
    for s in SITES:
        sub = [r for r, f in fs if f["site"] == s]
        if sub:
            out["by_site"][s] = _cell(sub)
    for key, bins, name in (("wind_mps", WIND_BINS, "by_wind_mps"), ("gps_error_m", GPS_BINS, "by_gps_error_m")):
        for lo, hi in bins:
            sub = [r for r, f in fs if lo <= f[key] < hi]
            if sub:
                out[name][f"{lo:g}-{min(hi, 10 if key == 'wind_mps' else 8):g}"] = _cell(sub)
    for label, pred in (("none", lambda f: f["gps_dropout_s"] == 0), ("dropout", lambda f: f["gps_dropout_s"] > 0)):
        sub = [r for r, f in fs if pred(f)]
        if sub:
            out["by_gps_dropout"][label] = _cell(sub)
    return out
