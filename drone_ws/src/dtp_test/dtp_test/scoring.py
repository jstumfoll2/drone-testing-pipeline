"""Ground-truth scoring of one landing run, using the companion paper's outcome classes.

arXiv 2505.12176 Table I splits every run into exactly one of:
  * success        landed on the target marker
  * collision      hit an obstacle at any point (failure)
  * poor landing   landed, but not on the target (off target, on a decoy), or
                   never landed (failsafe, timeout) (failure)

The paper does not publish its success radius; we use 0.5 m (half the 1 m pad,
so the vehicle centre is on the marker), and report the raw landing error too.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass
from typing import List, Optional, Sequence, Tuple

from dtp_test.worldgen import ScenarioSpec, min_obstacle_distance

VEHICLE_RADIUS_M = 0.35  # x500 hub + inner prop disc; arms tip at about 0.32 m
SUCCESS_RADIUS_M = 0.5


@dataclass
class RunScore:
    outcome: str  # "success" | "collision" | "poor_landing"
    detail: str
    landing_error_m: Optional[float]
    nearest_decoy_m: Optional[float]
    min_clearance_m: float
    collided_with: Optional[int]
    collision_time_s: Optional[float]
    landed: bool
    flight_time_s: float
    max_alt_m: float

    def to_dict(self) -> dict:
        return asdict(self)


def score_run(spec: ScenarioSpec, trajectory: Sequence[Tuple[float, float, float, float]],
              landed: bool, mission_ok: Optional[bool] = None,
              vehicle_radius: float = VEHICLE_RADIUS_M,
              success_radius: float = SUCCESS_RADIUS_M) -> RunScore:
    """``trajectory``: ground-truth (t, x, y, z) in world ENU, ordered by time."""
    if not trajectory:
        return RunScore("poor_landing", "no trajectory", None, None, float("inf"), None, None,
                        False, 0.0, 0.0)
    t0 = trajectory[0][0]
    min_clear, hit_idx, hit_t = float("inf"), None, None
    max_alt = 0.0
    for (t, x, y, z) in trajectory:
        max_alt = max(max_alt, z)
        d, i = min_obstacle_distance(spec, (x, y, z))
        if d < min_clear:
            min_clear = d
        if d < vehicle_radius and hit_idx is None:
            hit_idx, hit_t = i, t - t0
    flight_time = trajectory[-1][0] - t0
    _, fx, fy, fz = trajectory[-1]
    err = math.hypot(fx - spec.target.x, fy - spec.target.y)
    decoy_d = min((math.hypot(fx - d.x, fy - d.y) for d in spec.decoys), default=None)

    if hit_idx is not None:
        return RunScore("collision", f"obstacle {hit_idx} ({spec.obstacles[hit_idx].kind}, "
                        f"{spec.obstacles[hit_idx].role})", err if landed else None, decoy_d,
                        min_clear, hit_idx, hit_t, landed, flight_time, max_alt)
    if max_alt < 1.0:
        return RunScore("poor_landing", "never took off", None, decoy_d, min_clear, None, None,
                        landed, flight_time, max_alt)
    if not landed or fz > 0.5:
        return RunScore("poor_landing", "did not land (timeout)", None, decoy_d, min_clear, None,
                        None, landed, flight_time, max_alt)
    if err <= success_radius:
        return RunScore("success", "on target", err, decoy_d, min_clear, None, None, landed,
                        flight_time, max_alt)
    if decoy_d is not None and decoy_d <= success_radius:
        detail = "landed on decoy"
    elif mission_ok is False:
        detail = "failsafe landing"
    else:
        detail = "landed off target"
    return RunScore("poor_landing", detail, err, decoy_d, min_clear, None, None, landed,
                    flight_time, max_alt)


def summarise(scores: List[dict]) -> dict:
    """Aggregate per-run score dicts into the Table I style rates (percent)."""
    n = len(scores)
    if n == 0:
        return {"runs": 0}
    count = lambda k: sum(1 for s in scores if s["outcome"] == k)  # noqa: E731
    errs = [s["landing_error_m"] for s in scores if s["outcome"] == "success"]
    return {
        "runs": n,
        "success_pct": round(100.0 * count("success") / n, 2),
        "collision_pct": round(100.0 * count("collision") / n, 2),
        "poor_landing_pct": round(100.0 * count("poor_landing") / n, 2),
        "mean_success_error_m": round(sum(errs) / len(errs), 3) if errs else None,
    }
