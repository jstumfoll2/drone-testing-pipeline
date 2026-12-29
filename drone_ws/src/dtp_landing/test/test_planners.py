"""Planner tests on a synthetic wall."""

import numpy as np
import pytest

from dtp_landing.planners import GlobalRRTStarPlanner, InflatedGrid, LocalAStarPlanner, make_planner


def wall_points(n0=10.0, e_range=(-6, 6), d_range=(-14, 0), res=0.25):
    """A wall at north = n0 spanning east e_range, from ground up to 14 m."""
    es = np.arange(e_range[0], e_range[1], res)
    ds = np.arange(d_range[0], d_range[1], res)
    E, D = np.meshgrid(es, ds)
    return np.stack([np.full(E.size, n0), E.ravel(), D.ravel()], axis=1)


def seeded(planner):
    hits = wall_points()
    origin = np.array([0.0, 0.0, -10.0])
    planner.integrate(origin, hits, np.empty((0, 3)), 0.0)
    return planner


@pytest.mark.parametrize("cls", [LocalAStarPlanner, GlobalRRTStarPlanner])
def test_path_avoids_wall(cls):
    p = seeded(cls())
    start, goal = np.array([0.0, 0.0, -10.0]), np.array([20.0, 0.0, -10.0])
    path = p.plan(start, goal)
    assert np.allclose(path[-1], goal)
    grid = InflatedGrid(p.map, 0.5)
    pts = [start] + path
    for a, b in zip(pts[:-1], pts[1:]):
        assert grid.segment_free(a, b), (a, b)
    assert p.fallbacks == 0


def test_free_space_is_straight_line():
    p = LocalAStarPlanner()
    goal = np.array([5.0, 5.0, -10.0])
    assert len(p.plan(np.array([0.0, 0, -10]), goal)) == 1


def test_local_map_forgets():
    p = seeded(LocalAStarPlanner(memory_s=5.0))
    assert p.map.occupied_keys()
    p.map.prune(np.array([0.0, 0.0, -10.0]), 10.0)
    assert not p.map.occupied_keys()


def test_global_map_remembers():
    p = seeded(GlobalRRTStarPlanner())
    p.map.prune(np.array([0.0, 0.0, -10.0]), 1000.0)
    assert p.map.occupied_keys()


def test_make_planner():
    assert make_planner("v1") is None
    assert make_planner("V2").name.startswith("v2")
    with pytest.raises(ValueError):
        make_planner("v9")
