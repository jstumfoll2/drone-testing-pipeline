"""Obstacle-aware planners for MLS-V2 and MLS-V3 (ROS-free).

MLS-V2 (stand-in for EGO-Planner): a *local* voxel map that keeps only what was
seen in the last few seconds around the vehicle, and a budgeted 3D A* over it.
Like the paper's V2 it reacts to what is in view now and forgets obstacles that
leave the window, so it can be surprised by obstacles it already passed or
cannot see (narrow forward field of view).

MLS-V3 (stand-in for OctoMap + RRT*): a *persistent* global log-odds voxel map
that accumulates every depth frame, and RRT* with path shortcutting over it.

Both inflate obstacles by the vehicle radius plus a margin, and both hold
position when no path is found, then replan.
"""

from __future__ import annotations

import heapq
import math
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

Voxel = Tuple[int, int, int]


class VoxelMap:
    """Sparse log-odds occupancy map in local NED."""

    def __init__(self, resolution: float = 0.5, hit: float = 0.85, miss: float = -0.4,
                 clamp: Tuple[float, float] = (-2.0, 3.5), occupied: float = 0.7,
                 decay_s: Optional[float] = None, window_m: Optional[float] = None) -> None:
        self.res = resolution
        self.hit, self.miss = hit, miss
        self.lo, self.hi = clamp
        self.occ = occupied
        self.decay_s = decay_s
        self.window_m = window_m
        self.cells: Dict[Voxel, float] = {}
        self.stamp: Dict[Voxel, float] = {}

    def key(self, p: Sequence[float]) -> Voxel:
        return (int(math.floor(p[0] / self.res)), int(math.floor(p[1] / self.res)),
                int(math.floor(p[2] / self.res)))

    def centre(self, k: Voxel) -> np.ndarray:
        return (np.array(k, dtype=float) + 0.5) * self.res

    def _update(self, k: Voxel, delta: float, t: float) -> None:
        v = min(self.hi, max(self.lo, self.cells.get(k, 0.0) + delta))
        self.cells[k] = v
        self.stamp[k] = t

    def integrate(self, origin: np.ndarray, hits: np.ndarray, frees: np.ndarray, t: float) -> None:
        origin = np.asarray(origin, dtype=float)
        free_keys = set()
        for end in list(hits) + list(frees):
            seg = end - origin
            n = int(np.linalg.norm(seg) / self.res)
            for i in range(n):
                free_keys.add(self.key(origin + seg * (i / max(n, 1))))
        hit_keys = {self.key(h) for h in hits}
        for k in free_keys - hit_keys:
            self._update(k, self.miss, t)
        for k in hit_keys:
            self._update(k, self.hit, t)
        self.prune(origin, t)

    def prune(self, centre: np.ndarray, t: float) -> None:
        if self.decay_s is None and self.window_m is None:
            return
        drop = []
        for k, st in self.stamp.items():
            if self.decay_s is not None and t - st > self.decay_s:
                drop.append(k)
            elif self.window_m is not None and np.max(np.abs(self.centre(k) - centre)) > self.window_m:
                drop.append(k)
        for k in drop:
            self.cells.pop(k, None)
            self.stamp.pop(k, None)

    def occupied_keys(self) -> List[Voxel]:
        return [k for k, v in self.cells.items() if v >= self.occ]


class InflatedGrid:
    """Occupied voxels dilated by ``radius`` for fast collision checks."""

    def __init__(self, vmap: VoxelMap, radius: float, ground_d: float = 0.0,
                 min_clearance: float = 1.0) -> None:
        self.res = vmap.res
        self.vmap = vmap
        r = int(math.ceil(radius / self.res))
        offs = [(i, j, k) for i in range(-r, r + 1) for j in range(-r, r + 1) for k in range(-r, r + 1)
                if (i * i + j * j + k * k) * self.res ** 2 <= (radius + 0.5 * self.res) ** 2]
        self.blocked = set()
        for (a, b, c) in vmap.occupied_keys():
            for (i, j, k) in offs:
                self.blocked.add((a + i, b + j, c + k))
        self.floor_d = ground_d - min_clearance  # stay at least this high in transit

    def without_near(self, p: Sequence[float], radius: float) -> "InflatedGrid":
        """Copy with the blocked cells within ``radius`` of ``p`` cleared, so a vehicle
        that already sits in an inflated zone (or a spurious voxel) can plan its way out."""
        g = InflatedGrid.__new__(InflatedGrid)
        g.res, g.vmap, g.floor_d = self.res, self.vmap, self.floor_d
        c = self.vmap.key(p)
        r = int(math.ceil(radius / self.res))
        near = {(c[0] + i, c[1] + j, c[2] + k) for i in range(-r, r + 1) for j in range(-r, r + 1)
                for k in range(-r, r + 1)}
        g.blocked = self.blocked - near
        return g

    def free(self, p: Sequence[float]) -> bool:
        return self.vmap.key(p) not in self.blocked

    def segment_free(self, a: np.ndarray, b: np.ndarray) -> bool:
        d = float(np.linalg.norm(b - a))
        n = max(1, int(d / (self.res * 0.5)))
        return all(self.free(a + (b - a) * (i / n)) for i in range(n + 1))


def shortcut(path: List[np.ndarray], grid: InflatedGrid) -> List[np.ndarray]:
    if len(path) < 3:
        return path
    out = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not grid.segment_free(path[i], path[j]):
            j -= 1
        out.append(path[j])
        i = j
    return out


class _MapPlannerBase:
    """Map bookkeeping shared by V2 and V3: cached inflated grid, path checks."""

    map: VoxelMap
    radius: float

    def integrate(self, origin, hits, frees, t) -> None:
        self.map.integrate(origin, hits, frees, t)
        self._grid = None

    def grid(self) -> "InflatedGrid":
        if getattr(self, "_grid", None) is None:
            self._grid = InflatedGrid(self.map, self.radius)
        return self._grid

    def grid_from(self, start: np.ndarray) -> "InflatedGrid":
        g = self.grid()
        return g if g.free(start) else g.without_near(start, self.radius)

    def blocked(self, pos: np.ndarray, path: List[np.ndarray]) -> bool:
        """True if the remaining path now crosses a known obstacle (triggers a replan)."""
        g = self.grid_from(pos)
        pts = [np.asarray(pos, dtype=float)] + [np.asarray(p, dtype=float) for p in path]
        return any(not g.segment_free(a, b) for a, b in zip(pts[:-1], pts[1:]))


class LocalAStarPlanner(_MapPlannerBase):
    """MLS-V2: local, short-memory voxel map + budgeted A*."""

    name = "v2-local-astar"

    def __init__(self, resolution: float = 0.5, window_m: float = 12.0, memory_s: float = 6.0,
                 radius: float = 1.2, max_nodes: int = 60000, horizon_m: float = 10.0) -> None:
        self.map = VoxelMap(resolution, decay_s=memory_s, window_m=window_m)
        self.radius = radius
        self.max_nodes = max_nodes
        self.horizon = horizon_m
        self.fallbacks = 0
        self.plans = 0

    def plan(self, start: np.ndarray, goal: np.ndarray) -> List[np.ndarray]:
        self.plans += 1
        grid = self.grid_from(start)
        if grid.segment_free(start, goal):
            return [goal]
        # Local goal: the point on the line to the goal at the horizon distance.
        d = float(np.linalg.norm(goal - start))
        sub_goal = goal if d <= self.horizon else start + (goal - start) / d * self.horizon
        if not grid.free(sub_goal):
            # Slide the local goal along the line past the obstacle (then back towards us).
            u = (goal - start) / max(d, 1e-9)
            dist_sub = float(np.linalg.norm(sub_goal - start))
            for off in list(np.arange(0.5, d - dist_sub + 0.5, 0.5)) + list(-np.arange(0.5, dist_sub, 0.5)):
                cand = start + u * min(d, dist_sub + off)
                if grid.free(cand):
                    sub_goal = cand
                    break
        path = self._astar(grid, start, sub_goal)
        if path is None:
            # No way forward known: hold and wait for the map/replan (EGO-Planner also stops).
            self.fallbacks += 1
            return [np.asarray(start, dtype=float)]
        path = shortcut(path, grid)
        if np.linalg.norm(path[-1] - goal) > 1e-6:
            path = path + [goal]
        return path[1:]

    def _astar(self, grid: InflatedGrid, start: np.ndarray, goal: np.ndarray):
        res = grid.res
        s, g = grid.vmap.key(start), grid.vmap.key(goal)
        nbrs = [(i, j, k) for i in (-1, 0, 1) for j in (-1, 0, 1) for k in (-1, 0, 1) if (i, j, k) != (0, 0, 0)]
        h = lambda a: res * math.dist(a, g)  # noqa: E731
        openq = [(h(s), 0.0, s)]
        came = {s: None}
        cost = {s: 0.0}
        expanded = 0
        best, best_h = s, h(s)

        def trace(end, final):
            keys = [end]
            while came[keys[-1]] is not None:
                keys.append(came[keys[-1]])
            pts = [grid.vmap.centre(k) for k in reversed(keys)]
            pts[0] = np.asarray(start, dtype=float)
            if final is not None:
                pts.append(np.asarray(final, dtype=float))
            return pts

        while openq and expanded < self.max_nodes:
            _, c, cur = heapq.heappop(openq)
            if cur == g or res * math.dist(cur, g) < res * 1.5:
                return trace(cur, goal)
            if h(cur) < best_h:
                best, best_h = cur, h(cur)
            expanded += 1
            for (i, j, k) in nbrs:
                nb = (cur[0] + i, cur[1] + j, cur[2] + k)
                if nb in grid.blocked:
                    continue
                if (nb[2] + 0.5) * res > grid.floor_d:  # too close to the ground
                    continue
                nc = c + res * math.sqrt(i * i + j * j + k * k)
                if nc < cost.get(nb, 1e18):
                    cost[nb] = nc
                    came[nb] = cur
                    heapq.heappush(openq, (nc + h(nb), nc, nb))
        # Budget spent or local goal unreachable (e.g. inside an obstacle): go to the
        # explored cell closest to it, like a receding-horizon local planner.
        if best != s and best_h < h(s) - res:
            return trace(best, None)
        return None


class GlobalRRTStarPlanner(_MapPlannerBase):
    """MLS-V3: persistent global log-odds map + RRT* with shortcutting."""

    name = "v3-global-rrtstar"

    def __init__(self, resolution: float = 0.5, radius: float = 1.2, iterations: int = 2500,
                 step_m: float = 2.0, goal_bias: float = 0.15, seed: int = 0) -> None:
        self.map = VoxelMap(resolution)
        self.radius = radius
        self.iterations = iterations
        self.step = step_m
        self.goal_bias = goal_bias
        self.rng = np.random.default_rng(seed)
        self.fallbacks = 0
        self.plans = 0

    def plan(self, start: np.ndarray, goal: np.ndarray) -> List[np.ndarray]:
        self.plans += 1
        start = np.asarray(start, dtype=float)
        goal = np.asarray(goal, dtype=float)
        grid = self.grid_from(start)
        if grid.segment_free(start, goal):
            return [goal]
        path = self._rrt_star(grid, start, goal)
        if path is None:
            self.fallbacks += 1
            return [start.copy()]
        return shortcut(path, grid)[1:]

    def _rrt_star(self, grid: InflatedGrid, start: np.ndarray, goal: np.ndarray):
        lo = np.minimum(start, goal) - np.array([15.0, 15.0, 6.0])
        hi = np.maximum(start, goal) + np.array([15.0, 15.0, 0.0])
        hi[2] = min(hi[2], grid.floor_d)
        lo[2] = min(lo[2], hi[2] - 1.0)
        nodes = [start]
        parent = [-1]
        cost = [0.0]
        best = None
        near_r = 2.5 * self.step
        for _ in range(self.iterations):
            x = goal if self.rng.random() < self.goal_bias else self.rng.uniform(lo, hi)
            arr = np.array(nodes)
            dists = np.linalg.norm(arr - x, axis=1)
            i_near = int(np.argmin(dists))
            d = dists[i_near]
            new = x if d <= self.step else nodes[i_near] + (x - nodes[i_near]) / d * self.step
            if not grid.free(new) or not grid.segment_free(nodes[i_near], new):
                continue
            # choose parent among neighbours
            nd = np.linalg.norm(arr - new, axis=1)
            neigh = [int(i) for i in np.where(nd < near_r)[0]]
            p_best, c_best = i_near, cost[i_near] + float(np.linalg.norm(new - nodes[i_near]))
            for i in neigh:
                c = cost[i] + float(nd[i])
                if c < c_best and grid.segment_free(nodes[i], new):
                    p_best, c_best = i, c
            nodes.append(new)
            parent.append(p_best)
            cost.append(c_best)
            k = len(nodes) - 1
            # rewire
            for i in neigh:
                c = c_best + float(nd[i])
                if c < cost[i] and grid.segment_free(new, nodes[i]):
                    parent[i] = k
                    cost[i] = c
            if np.linalg.norm(new - goal) < self.step and grid.segment_free(new, goal):
                total = c_best + float(np.linalg.norm(goal - new))
                if best is None or total < best[1]:
                    best = (k, total)
        if best is None:
            return None
        out = [goal]
        k = best[0]
        while k != -1:
            out.append(nodes[k])
            k = parent[k]
        return list(reversed(out))


def make_planner(version: str):
    v = version.lower()
    if v in ("v1", "pld"):  # pld = V1 search + PX4's own precision landing
        return None
    if v == "v2":
        return LocalAStarPlanner()
    if v == "v3":
        return GlobalRRTStarPlanner()
    raise ValueError(f"unknown landing system version {version!r} (expected v1, v2, v3 or pld)")
