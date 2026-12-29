import math
import xml.etree.ElementTree as ET

import pytest

from dtp_test.scoring import score_run, summarise
from dtp_test.worldgen import (Obstacle, ScenarioSpec, distance_to_obstacle, generate_campaign,
                               generate_scenario, write_world)


def test_campaign_is_deterministic_and_half_adverse():
    a = generate_campaign(3, 4)
    b = generate_campaign(3, 4)
    assert [s.to_dict() for s in a] == [s.to_dict() for s in b]
    assert sum(s.weather.adverse for s in a) == 6


def test_layout_constraints():
    for s in generate_campaign(10, 10):
        t = s.target
        assert 15 <= math.hypot(t.x, t.y) <= 35
        assert math.hypot(s.gps_estimate[0] - t.x, s.gps_estimate[1] - t.y) <= 3.5 + 1e-9
        for o in s.obstacles:
            assert math.hypot(o.x, o.y) >= o.footprint_radius() + 4.0 - 1e-9
            assert math.hypot(o.x - t.x, o.y - t.y) >= o.footprint_radius() + 2.5 - 1e-9
        assert any(o.role == "corridor" for o in s.obstacles)


def test_roundtrip():
    s = generate_scenario(2, 3)
    assert ScenarioSpec.from_dict(s.to_dict()).to_dict() == s.to_dict()


def test_world_sdf_is_valid_xml(tmp_path):
    s = generate_scenario(1, 1)
    path = write_world(s, str(tmp_path))
    root = ET.parse(path).getroot()
    world = root.find("world")
    assert world.get("name") == s.world_name
    names = {m.get("name") for m in world.findall("model")}
    assert "target_pad" in names and "ground_plane" in names
    assert len([n for n in names if n.startswith("obs")]) == len(s.obstacles)
    assert (tmp_path / "textures" / "aruco_0.png").exists()


def test_distance_to_box_and_tree():
    box = Obstacle("box", 10, 0, 0.0, 4, 2, 6)
    assert distance_to_obstacle(box, (10, 0, 3)) == 0
    assert distance_to_obstacle(box, (13, 0, 3)) == pytest.approx(1.0)
    assert distance_to_obstacle(box, (10, 0, 8)) == pytest.approx(2.0)
    rot = Obstacle("box", 0, 0, math.pi / 2, 4, 2, 6)
    assert distance_to_obstacle(rot, (0, 2.5, 1)) == pytest.approx(0.5)
    tree = Obstacle("tree", 0, 0, 0, 0.5, 0, 10)
    assert distance_to_obstacle(tree, (0, 0, 9.0)) == 0
    assert distance_to_obstacle(tree, (3.0, 0, 1.0)) == pytest.approx(2.75)


def _spec():
    s = generate_scenario(0, 0)
    s.obstacles = [Obstacle("box", 10, 0, 0, 2, 2, 12, "corridor")]
    s.decoys = []
    s.target.x, s.target.y = 20.0, 0.0
    return s


def traj(points, dt=1.0):
    return [(i * dt, *p) for i, p in enumerate(points)]


def test_scoring_outcomes():
    s = _spec()
    ok = score_run(s, traj([(0, 0, 0), (0, 3, 10), (20, 3, 10), (20.2, 0.1, 0.05)]), landed=True)
    assert ok.outcome == "success" and ok.landing_error_m < 0.3
    hit = score_run(s, traj([(0, 0, 0), (0, 0, 10), (10, 0, 10)]), landed=False)
    assert hit.outcome == "collision" and hit.collided_with == 0
    off = score_run(s, traj([(0, 0, 0), (0, 3, 10), (22, 3, 0.05)]), landed=True)
    assert off.outcome == "poor_landing" and off.detail == "landed off target"
    hover = score_run(s, traj([(0, 0, 0), (0, 3, 10), (20, 3, 10)]), landed=False)
    assert hover.outcome == "poor_landing" and "did not land" in hover.detail
    agg = summarise([ok.to_dict(), hit.to_dict(), off.to_dict(), hover.to_dict()])
    assert agg["success_pct"] == 25.0 and agg["collision_pct"] == 25.0 and agg["poor_landing_pct"] == 50.0
