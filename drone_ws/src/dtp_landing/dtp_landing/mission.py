"""ROS-free landing mission state machine shared by MLS-V1, V2 and V3.

Follows the flow of the companion paper (arXiv 2505.12176, Fig. 2):

  TAKEOFF -> TRANSIT (to the GPS estimate of the landing site)
          -> SEARCH (spiral around the estimate until the marker is seen)
          -> VALIDATION (collect detections over several frames; accept the
             cluster closest to the GPS estimate once it is dense and tight)
          -> DESCENT (centre over the marker and step down, keeping it in view)
          -> FINAL (below ``final_descent_alt_m`` hand over to PX4 Land)
          -> LANDED
  any state -> FAILSAFE on timeout or when the marker is lost for too long.

The versions differ only in what is plugged in:
  * ``planner``: how to get from A to B (V1 straight line, V2 local A*,
    V3 global map + RRT*). It is asked for a path on every replan.
  * the detector feeding ``add_detection`` (V1 ArUco, V2/V3 learned + ArUco).

Everything is in PX4 local NED (metres) and sim/vehicle time (seconds).
"""

from __future__ import annotations

import enum
import math
from dataclasses import dataclass, field
from typing import Callable, List, Optional, Sequence, Tuple

import numpy as np


class State(enum.Enum):
    TAKEOFF = "takeoff"
    TRANSIT = "transit"
    SEARCH = "search"
    VALIDATION = "validation"
    DESCENT = "descent"
    FINAL = "final"
    LANDED = "landed"
    FAILSAFE = "failsafe"


@dataclass
class MissionConfig:
    target_ned: Tuple[float, float]  # GPS estimate of the landing site (north, east)
    ground_d: float = 0.0  # NED down of the landing surface (0 = take-off height)
    cruise_alt_m: float = 10.0
    search_alt_m: float = 8.0
    cruise_speed_mps: float = 3.0
    waypoint_radius_m: float = 0.8
    spiral_step_m: float = 2.5  # radial growth per turn
    spiral_max_radius_m: float = 9.0
    search_timeout_s: float = 90.0
    validation_window_s: float = 4.0
    validation_min_detections: int = 4
    validation_max_spread_m: float = 0.6
    cluster_radius_m: float = 1.5
    max_validation_attempts: int = 3
    descent_rate_mps: float = 0.8
    descent_step_m: float = 1.0
    centre_tolerance_m: float = 0.35  # horizontal error allowed before stepping down
    final_descent_alt_m: float = 1.5
    marker_lost_timeout_s: float = 8.0
    mission_timeout_s: float = 300.0
    replan_period_s: float = 1.0
    stuck_timeout_s: float = 15.0
    max_climb_m: float = 9.0
    estimate_gain: float = 0.35  # low-pass gain for marker position updates
    # PX4 precision-landing baseline: after validation, hand the marker to PX4's
    # own precision landing (AUTO_PRECLAND fed by LANDING_TARGET) instead of
    # descending under our control.
    precland_handover: bool = False


@dataclass
class Detection:
    t: float
    ned: np.ndarray  # marker centre in local NED


@dataclass
class Command:
    """What the state machine wants the vehicle to do this tick."""

    kind: str  # "setpoint" | "land" | "precland" | "hold" | "done" | "failsafe"
    position_ned: Optional[np.ndarray] = None
    yaw: float = float("nan")
    note: str = ""


Planner = Callable[[np.ndarray, np.ndarray], List[np.ndarray]]


def straight_line_planner(start: np.ndarray, goal: np.ndarray) -> List[np.ndarray]:
    """MLS-V1: no obstacle awareness, fly straight at the goal."""
    return [np.asarray(goal, dtype=float)]


def spiral_waypoints(centre: Sequence[float], step_m: float, max_radius_m: float,
                     d: float, points_per_turn: int = 12) -> List[np.ndarray]:
    """Archimedean spiral around ``centre`` (north, east) at NED down ``d``."""
    pts = [np.array([centre[0], centre[1], d])]
    k = 1
    while True:
        theta = 2.0 * math.pi * k / points_per_turn
        r = step_m * theta / (2.0 * math.pi)
        if r > max_radius_m:
            break
        pts.append(np.array([centre[0] + r * math.cos(theta), centre[1] + r * math.sin(theta), d]))
        k += 1
    return pts


@dataclass
class Mission:
    cfg: MissionConfig
    planner: Planner = straight_line_planner
    state: State = State.TAKEOFF
    log: List[Tuple[float, str]] = field(default_factory=list)

    blocked: Optional[Callable[[np.ndarray, List[np.ndarray]], bool]] = None

    def __post_init__(self) -> None:
        self._t0: Optional[float] = None
        self._state_t: float = 0.0
        self._path: List[np.ndarray] = []
        self._last_plan_t = -1e9
        self._goal: Optional[np.ndarray] = None
        self._detections: List[Detection] = []
        self._marker: Optional[np.ndarray] = None
        self._last_seen_t = -1e9
        self._validation_attempts = 0
        self._step_d: Optional[float] = None
        self._climb = 0.0  # extra transit altitude added by the stuck recovery
        self._best_dist = float("inf")
        self._best_t = 0.0
        self._climb_xy: Optional[np.ndarray] = None
        self.failure_reason = ""

    # ------------------------------------------------------------------ inputs
    def add_detection(self, t: float, marker_ned: Sequence[float]) -> None:
        det = Detection(t, np.asarray(marker_ned, dtype=float))
        self._detections.append(det)
        self._detections = [d for d in self._detections if t - d.t < 30.0]
        if self.state in (State.DESCENT, State.FINAL) and self._marker is not None:
            # Track the validated marker only; ignore detections of other markers.
            if np.linalg.norm(det.ned[:2] - self._marker[:2]) < self.cfg.cluster_radius_m:
                g = self.cfg.estimate_gain
                self._marker = (1 - g) * self._marker + g * det.ned
                self._last_seen_t = t
        elif self.state in (State.SEARCH, State.VALIDATION, State.TRANSIT):
            self._last_seen_t = t

    @property
    def marker_estimate(self) -> Optional[np.ndarray]:
        return None if self._marker is None else self._marker.copy()

    # ------------------------------------------------------------------ helpers
    def _enter(self, t: float, state: State, note: str = "") -> None:
        self.state = state
        self._state_t = t
        self._path = []
        self._goal = None
        self.log.append((t, f"{state.value}{': ' + note if note else ''}"))

    def _alt_d(self, alt_m: float) -> float:
        return self.cfg.ground_d - alt_m

    def _follow(self, t: float, pos: np.ndarray, goal: np.ndarray) -> Command:
        """Follow the planner's path to ``goal``, replanning periodically."""
        stale = (self.blocked is not None and self._path and t - self._last_plan_t > 0.2
                 and self.blocked(pos, self._path))
        if (stale or self._goal is None or np.linalg.norm(goal - self._goal) > 0.5
                or t - self._last_plan_t > self.cfg.replan_period_s or not self._path):
            path = self.planner(pos.copy(), goal.copy())
            self._path = [np.asarray(p, dtype=float) for p in path] or [goal]
            self._goal = goal.copy()
            self._last_plan_t = t
        while len(self._path) > 1 and np.linalg.norm(self._path[0] - pos) < self.cfg.waypoint_radius_m:
            self._path.pop(0)
        wp = self._path[0]
        # Carrot: never command more than a few metres ahead so speed stays bounded.
        delta = wp - pos
        dist = float(np.linalg.norm(delta))
        lead = 1.0 * self.cfg.cruise_speed_mps  # PX4's position loop then flies at about cruise speed
        target = wp if dist <= lead else pos + delta / dist * lead
        yaw = math.atan2(delta[1], delta[0]) if np.linalg.norm(delta[:2]) > 1.0 else float("nan")
        return Command("setpoint", target, yaw)

    def _arrived(self, pos: np.ndarray, goal: np.ndarray, tol: Optional[float] = None) -> bool:
        return float(np.linalg.norm(pos - goal)) < (tol or self.cfg.waypoint_radius_m)

    def _clusters(self, since: float) -> List[Tuple[np.ndarray, int, float]]:
        """Greedy clustering of recent detections: (centre, count, spread)."""
        pts = [d.ned for d in self._detections if d.t >= since]
        clusters: List[List[np.ndarray]] = []
        for p in pts:
            for c in clusters:
                if np.linalg.norm(np.mean(c, axis=0)[:2] - p[:2]) < self.cfg.cluster_radius_m:
                    c.append(p)
                    break
            else:
                clusters.append([p])
        out = []
        for c in clusters:
            arr = np.array(c)
            centre = np.median(arr, axis=0)
            spread = float(np.max(np.linalg.norm(arr[:, :2] - centre[:2], axis=1)))
            out.append((centre, len(c), spread))
        return out

    def _fail(self, t: float, why: str) -> Command:
        self.failure_reason = why
        self._enter(t, State.FAILSAFE, why)
        return Command("failsafe", note=why)

    # ------------------------------------------------------------------ step
    def step(self, t: float, pos_ned: Sequence[float], landed: bool = False) -> Command:
        pos = np.asarray(pos_ned, dtype=float)
        if self._t0 is None:
            self._t0 = t
            self._state_t = t
            self.log.append((t, "takeoff"))
        c = self.cfg
        if self.state in (State.LANDED,):
            return Command("done")
        if self.state == State.FAILSAFE:
            return Command("failsafe", note=self.failure_reason)
        if t - self._t0 > c.mission_timeout_s:
            return self._fail(t, "mission timeout")

        tn, te = c.target_ned
        if self.state == State.TAKEOFF:
            goal = np.array([pos[0] if self._goal is None else self._goal[0],
                             pos[1] if self._goal is None else self._goal[1], self._alt_d(c.cruise_alt_m)])
            self._goal = goal
            # Face the landing site while climbing, so a forward sensor sees the route first.
            yaw = math.atan2(te - pos[1], tn - pos[0])
            if abs(pos[2] - goal[2]) < 0.3:
                self._enter(t, State.TRANSIT)
            return Command("setpoint", goal, yaw)

        if self.state == State.TRANSIT:
            goal = np.array([tn, te, self._alt_d(c.cruise_alt_m + self._climb)])
            # Stuck recovery: no 1 m of progress in stuck_timeout_s -> climb and replan.
            d_goal = float(np.linalg.norm(pos[:2] - goal[:2]))
            if d_goal < self._best_dist - 1.0:
                self._best_dist, self._best_t = d_goal, t
            elif t - self._best_t > c.stuck_timeout_s and self._climb < c.max_climb_m:
                self._climb = min(c.max_climb_m, self._climb + 3.0)
                self._best_t = t
                self._path = []
                self._climb_xy = pos[:2].copy()
                self.log.append((t, f"stuck: climbing to {c.cruise_alt_m + self._climb:.0f} m"))
            if self._climb_xy is not None:
                # Climb straight up first (the planner may have no way forward at this height).
                if abs(pos[2] - goal[2]) > 0.4:
                    return Command("setpoint", np.array([self._climb_xy[0], self._climb_xy[1], goal[2]]))
                self._climb_xy = None
            if self._arrived(pos, goal, 1.5):
                self._enter(t, State.SEARCH)
                self._spiral = spiral_waypoints((tn, te), c.spiral_step_m, c.spiral_max_radius_m,
                                                self._alt_d(c.search_alt_m))
                return Command("setpoint", self._spiral[0])
            return self._follow(t, pos, goal)

        if self.state == State.SEARCH:
            clusters = self._clusters(self._state_t)
            if clusters:
                self._enter(t, State.VALIDATION, f"{len(clusters)} candidate(s)")
                return Command("hold", pos)
            if t - self._state_t > c.search_timeout_s:
                return self._fail(t, "search timeout")
            if self._arrived(pos, self._spiral[0], 1.0) and len(self._spiral) > 1:
                self._spiral.pop(0)
            elif self._arrived(pos, self._spiral[0], 1.0):
                # Spiral exhausted: start again from the centre.
                self._spiral = spiral_waypoints((tn, te), c.spiral_step_m, c.spiral_max_radius_m,
                                                self._alt_d(c.search_alt_m))
            return self._follow(t, pos, self._spiral[0])

        if self.state == State.VALIDATION:
            clusters = self._clusters(self._state_t)
            if clusters:
                # Among candidates, prefer the one closest to the GPS estimate.
                clusters.sort(key=lambda cl: math.hypot(cl[0][0] - tn, cl[0][1] - te))
                centre, count, spread = clusters[0]
                if count >= c.validation_min_detections and spread <= c.validation_max_spread_m:
                    self._marker = centre.copy()
                    self._last_seen_t = t
                    self._step_d = pos[2]
                    if c.precland_handover:
                        self._enter(t, State.FINAL, f"marker at N{centre[0]:.2f} E{centre[1]:.2f}, PX4 precland")
                        return Command("precland", centre.copy())
                    self._enter(t, State.DESCENT, f"marker at N{centre[0]:.2f} E{centre[1]:.2f}")
                    return Command("setpoint", np.array([centre[0], centre[1], pos[2]]))
                hover = np.array([centre[0], centre[1], self._alt_d(c.search_alt_m)])
            else:
                hover = pos.copy()
            if t - self._state_t > c.validation_window_s * 3:
                self._validation_attempts += 1
                if self._validation_attempts >= c.max_validation_attempts:
                    return self._fail(t, "validation failed")
                self._enter(t, State.SEARCH, "validation retry")
                self._spiral = spiral_waypoints((tn, te), c.spiral_step_m, c.spiral_max_radius_m,
                                                self._alt_d(c.search_alt_m))
                return Command("hold", pos)
            return self._follow(t, pos, hover)

        if self.state == State.DESCENT:
            m = self._marker
            if t - self._last_seen_t > c.marker_lost_timeout_s:
                return self._fail(t, "marker lost during descent")
            horiz_err = float(np.linalg.norm(pos[:2] - m[:2]))
            height = m[2] - pos[2]  # metres above the marker (NED: down positive)
            if height <= c.final_descent_alt_m + 0.2 and horiz_err < c.centre_tolerance_m:
                self._enter(t, State.FINAL)
                return Command("land", np.array([m[0], m[1], pos[2]]))
            if horiz_err < c.centre_tolerance_m and abs(pos[2] - self._step_d) < 0.3:
                self._step_d = min(self._step_d + c.descent_step_m, m[2] - c.final_descent_alt_m)
            return Command("setpoint", np.array([m[0], m[1], self._step_d]), self._yaw_hold())

        if self.state == State.FINAL:
            if landed:
                self._enter(t, State.LANDED)
                return Command("done")
            kind = "precland" if c.precland_handover else "land"
            return Command(kind, None if self._marker is None else self._marker.copy())

        return Command("hold", pos)

    def _yaw_hold(self) -> float:
        return float("nan")
