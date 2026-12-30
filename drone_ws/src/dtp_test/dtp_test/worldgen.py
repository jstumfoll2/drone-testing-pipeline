"""Procedural landing scenarios and Gazebo worlds (ROS-free).

Mirrors the companion paper's SIL campaign (arXiv 2505.12176, Sec. IV): the
drone takes off at the origin and flies to a GPS estimate of the landing site;
the real marker and look-alike decoy markers sit near it; obstacles (buildings,
trees, poles) stand between and around; half the scenarios have adverse
conditions (wind with gusts, low sun and long shadows, dim light, camera noise).

``generate_campaign`` lays out ``maps x scenarios_per_map`` scenarios: the map id
seeds the obstacle field, the scenario id seeds the target, decoys and weather.

``write_world`` turns a spec into a self-contained SDF world (plus marker
textures) that PX4's Gazebo integration can load as ``PX4_GZ_WORLD``.
Coordinates are world ENU metres; the vehicle spawns at the origin.
"""

from __future__ import annotations

import json
import math
import os
from dataclasses import asdict, dataclass, field
from typing import List, Optional, Sequence, Tuple

import numpy as np

# --------------------------------------------------------------------------- spec


@dataclass
class Obstacle:
    kind: str  # "box" | "cylinder" | "tree"
    x: float
    y: float
    yaw: float = 0.0
    size_x: float = 1.0  # box: footprint; cylinder/tree: diameter in size_x
    size_y: float = 1.0
    height: float = 5.0
    role: str = "scatter"  # "corridor" | "site" | "scatter"

    def footprint_radius(self) -> float:
        if self.kind == "box":
            return 0.5 * math.hypot(self.size_x, self.size_y)
        if self.kind == "tree":
            return 0.5 * max(self.size_x, self.crown_d())
        return 0.5 * self.size_x

    def crown_d(self) -> float:
        return 0.45 * self.height if self.kind == "tree" else 0.0


@dataclass
class Pad:
    x: float
    y: float
    marker_id: int = 0
    length_m: float = 1.0
    yaw: float = 0.0
    decoy: bool = False


@dataclass
class Weather:
    adverse: bool = False
    wind_mps: float = 0.0
    wind_dir_rad: float = 0.0
    gust_mps: float = 0.0
    sun_elevation_deg: float = 60.0
    sun_azimuth_deg: float = 30.0
    sun_intensity: float = 1.0
    ambient: float = 0.4
    camera_noise_std: float = 0.0


@dataclass
class ScenarioSpec:
    name: str
    map_id: int
    scenario_id: int
    target: Pad
    gps_estimate: Tuple[float, float]
    decoys: List[Pad] = field(default_factory=list)
    obstacles: List[Obstacle] = field(default_factory=list)
    weather: Weather = field(default_factory=Weather)
    cruise_alt_m: float = 10.0
    dictionary: str = "DICT_4X4_50"
    # Indoor (Phase 3) fields; outdoor scenarios keep the defaults.
    environment: str = "outdoor"  # "outdoor" | "indoor"
    search_alt_m: float = 8.0
    success_radius_m: float = 0.5
    test: str = "landing"  # indoor test case, see dtp_test.indoor.INDOOR_TESTS
    geofence: Optional[List[float]] = None  # [x_min, x_max, y_min, y_max, z_max] world ENU

    @property
    def world_name(self) -> str:
        return f"dtp_{self.name}"

    def to_dict(self) -> dict:
        return asdict(self)

    @staticmethod
    def from_dict(d: dict) -> "ScenarioSpec":
        d = dict(d)
        d["target"] = Pad(**d["target"])
        d["decoys"] = [Pad(**p) for p in d.get("decoys", [])]
        d["obstacles"] = [Obstacle(**o) for o in d.get("obstacles", [])]
        d["weather"] = Weather(**d.get("weather", {}))
        d["gps_estimate"] = tuple(d["gps_estimate"])
        return ScenarioSpec(**d)


# --------------------------------------------------------------------------- generation

ORIGIN_CLEAR_M = 4.0
PAD_CLEAR_M = 2.5


def _clear(o: Obstacle, keep: Sequence[Tuple[float, float, float]], others: Sequence[Obstacle]) -> bool:
    r = o.footprint_radius()
    for (x, y, rad) in keep:
        if math.hypot(o.x - x, o.y - y) < r + rad:
            return False
    for p in others:
        if math.hypot(o.x - p.x, o.y - p.y) < r + p.footprint_radius() + 0.5:
            return False
    return True


def _random_obstacle(rng: np.random.Generator, x: float, y: float, role: str) -> Obstacle:
    kind = rng.choice(["box", "tree", "cylinder"], p=[0.45, 0.4, 0.15])
    if kind == "box":
        return Obstacle("box", x, y, float(rng.uniform(0, math.pi)), float(rng.uniform(3, 8)),
                        float(rng.uniform(3, 8)), float(rng.uniform(5, 18)), role)
    if kind == "tree":
        return Obstacle("tree", x, y, 0.0, float(rng.uniform(0.4, 0.8)), 0.0,
                        float(rng.uniform(6, 13)), role)
    return Obstacle("cylinder", x, y, 0.0, float(rng.uniform(0.3, 1.2)), 0.0,
                    float(rng.uniform(8, 16)), role)


def generate_scenario(map_id: int, scenario_id: int, adverse: Optional[bool] = None,
                      base_seed: int = 2505) -> ScenarioSpec:
    """One scenario: map_id seeds the layout family, scenario_id the specifics."""
    map_rng = np.random.default_rng([base_seed, map_id])
    rng = np.random.default_rng([base_seed, map_id, scenario_id])
    if adverse is None:
        adverse = scenario_id % 2 == 1  # half of each map's scenarios are adverse

    # Landing site: the map fixes the general direction, the scenario the spot.
    bearing = float(map_rng.uniform(0, 2 * math.pi)) + float(rng.normal(0, 0.35))
    dist = float(rng.uniform(18, 32))
    tx, ty = dist * math.cos(bearing), dist * math.sin(bearing)
    target = Pad(tx, ty, 0, 1.0, float(rng.uniform(0, 2 * math.pi)))

    # GPS estimate: a few metres off (consumer GNSS + map error).
    err = rng.normal(0, 1.4, 2)
    n = float(np.linalg.norm(err))
    if n > 3.5:
        err *= 3.5 / n
    gps = (tx + float(err[0]), ty + float(err[1]))

    decoys: List[Pad] = []
    for _ in range(int(rng.integers(0, 3))):
        for _try in range(30):
            a, r = rng.uniform(0, 2 * math.pi), rng.uniform(3.0, 7.0)
            dx, dy = tx + r * math.cos(a), ty + r * math.sin(a)
            if all(math.hypot(dx - p.x, dy - p.y) > 2.5 for p in decoys):
                same = bool(rng.random() < 0.5)
                decoys.append(Pad(float(dx), float(dy), 0 if same else int(rng.integers(1, 50)), 1.0,
                                  float(rng.uniform(0, 2 * math.pi)), True))
                break

    keep = [(0.0, 0.0, ORIGIN_CLEAR_M), (tx, ty, PAD_CLEAR_M)] + [(p.x, p.y, 1.5) for p in decoys]
    obstacles: List[Obstacle] = []

    def place(role: str, sampler, tries: int = 60) -> None:
        for _ in range(tries):
            x, y = sampler()
            o = _random_obstacle(rng, x, y, role)
            if _clear(o, keep, obstacles):
                obstacles.append(o)
                return

    ux, uy = tx / dist, ty / dist
    # Corridor obstacles: on or near the straight line from take-off to the site.
    n_corr = int(map_rng.integers(1, 4))
    for _ in range(n_corr):
        def corridor():
            s = rng.uniform(6.0, dist - 5.0)
            lat = rng.normal(0, 1.2)
            return s * ux - lat * uy, s * uy + lat * ux
        place("corridor", corridor)
    # Site obstacles: trees/buildings around the landing pad.
    for _ in range(int(rng.integers(1, 4))):
        def site():
            a, r = rng.uniform(0, 2 * math.pi), rng.uniform(3.5, 8.0)
            return tx + r * math.cos(a), ty + r * math.sin(a)
        place("site", site)
    # Scatter: the rest of the map.
    for _ in range(int(map_rng.integers(4, 9))):
        def scatter():
            return rng.uniform(-30, 30) + tx / 2, rng.uniform(-30, 30) + ty / 2
        place("scatter", scatter)

    if adverse:
        w = Weather(True, float(rng.uniform(3, 8)), float(rng.uniform(0, 2 * math.pi)),
                    float(rng.uniform(1, 3)), float(rng.uniform(12, 30)), float(rng.uniform(0, 360)),
                    float(rng.uniform(0.5, 0.9)), float(rng.uniform(0.15, 0.3)),
                    float(rng.uniform(0.02, 0.06)))
    else:
        w = Weather(False, float(rng.uniform(0, 2)), float(rng.uniform(0, 2 * math.pi)), 0.5,
                    float(rng.uniform(45, 80)), float(rng.uniform(0, 360)), 1.0, 0.4, 0.0)

    return ScenarioSpec(f"m{map_id:02d}s{scenario_id:02d}", map_id, scenario_id, target, gps,
                        decoys, obstacles, w)


def generate_campaign(maps: int = 10, scenarios_per_map: int = 10, base_seed: int = 2505) -> List[ScenarioSpec]:
    return [generate_scenario(m, s, base_seed=base_seed)
            for m in range(maps) for s in range(scenarios_per_map)]


# --------------------------------------------------------------------------- SDF

def marker_texture(path: str, marker_id: int, dictionary: str = "DICT_4X4_50", px: int = 600) -> str:
    """Write a printable ArUco pad texture (marker plus white border) to ``path``."""
    import cv2

    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
    inner = int(px * 0.8)
    if hasattr(cv2.aruco, "generateImageMarker"):
        img = cv2.aruco.generateImageMarker(d, marker_id, inner)
    else:  # OpenCV <= 4.6
        img = cv2.aruco.drawMarker(d, marker_id, inner)
    pad = np.full((px, px), 255, np.uint8)
    o = (px - inner) // 2
    pad[o:o + inner, o:o + inner] = img
    cv2.imwrite(path, pad)
    return path


def _material(rgb: Sequence[float]) -> str:
    r, g, b = rgb
    return (f"<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>"
            f"<specular>0.1 0.1 0.1 1</specular></material>")


def _obstacle_sdf(i: int, o: Obstacle) -> str:
    if o.kind == "box":
        geom = f"<box><size>{o.size_x:.3f} {o.size_y:.3f} {o.height:.3f}</size></box>"
        shade = 0.45 + 0.1 * (i % 4)
        body = (f"<collision name='c'><geometry>{geom}</geometry></collision>"
                f"<visual name='v'><geometry>{geom}</geometry>{_material((shade, shade * 0.95, shade * 0.9))}</visual>")
        pose = f"{o.x:.3f} {o.y:.3f} {o.height / 2:.3f} 0 0 {o.yaw:.3f}"
        return f"<model name='obs{i}'><static>true</static><pose>{pose}</pose><link name='l'>{body}</link></model>"
    if o.kind == "cylinder":
        geom = f"<cylinder><radius>{o.size_x / 2:.3f}</radius><length>{o.height:.3f}</length></cylinder>"
        body = (f"<collision name='c'><geometry>{geom}</geometry></collision>"
                f"<visual name='v'><geometry>{geom}</geometry>{_material((0.35, 0.35, 0.38))}</visual>")
        return (f"<model name='obs{i}'><static>true</static><pose>{o.x:.3f} {o.y:.3f} {o.height / 2:.3f} 0 0 0</pose>"
                f"<link name='l'>{body}</link></model>")
    # tree: trunk + crown sphere
    crown_r = o.crown_d() / 2
    trunk_h = o.height - crown_r
    trunk = f"<cylinder><radius>{o.size_x / 2:.3f}</radius><length>{trunk_h:.3f}</length></cylinder>"
    crown = f"<sphere><radius>{crown_r:.3f}</radius></sphere>"
    return (f"<model name='obs{i}'><static>true</static><pose>{o.x:.3f} {o.y:.3f} 0 0 0 0</pose><link name='l'>"
            f"<collision name='ct'><pose>0 0 {trunk_h / 2:.3f} 0 0 0</pose><geometry>{trunk}</geometry></collision>"
            f"<visual name='vt'><pose>0 0 {trunk_h / 2:.3f} 0 0 0</pose><geometry>{trunk}</geometry>{_material((0.35, 0.25, 0.15))}</visual>"
            f"<collision name='cc'><pose>0 0 {trunk_h:.3f} 0 0 0</pose><geometry>{crown}</geometry></collision>"
            f"<visual name='vc'><pose>0 0 {trunk_h:.3f} 0 0 0</pose><geometry>{crown}</geometry>{_material((0.15, 0.4, 0.15))}</visual>"
            f"</link></model>")


def _pad_sdf(name: str, p: Pad, texture: str) -> str:
    size = p.length_m / 0.8  # the texture has a 10% white border on each side
    geom = f"<box><size>{size:.3f} {size:.3f} 0.02</size></box>"
    return (f"<model name='{name}'><static>true</static><pose>{p.x:.3f} {p.y:.3f} 0.01 0 0 {p.yaw:.3f}</pose>"
            f"<link name='l'><visual name='v'><geometry>{geom}</geometry><material>"
            f"<diffuse>1 1 1 1</diffuse><specular>0.05 0.05 0.05 1</specular>"
            f"<pbr><metal><albedo_map>{texture}</albedo_map><roughness>0.9</roughness><metalness>0</metalness></metal></pbr>"
            f"</material></visual></link></model>")


VEHICLE_MODEL = "dtp_x500"
VEHICLE_INSTANCE = "dtp_x500_0"
DOWN_CAM = {"width": 640, "height": 480, "hfov": 1.74, "rate": 15}
DEPTH_CAM = {"width": 160, "height": 120, "hfov": 1.274, "near": 0.2, "far": 19.1, "rate": 10}


def write_vehicle(out_dir: str, camera_noise_std: float = 0.0) -> str:
    """Write the dtp_x500 model: PX4's x500 + down camera + forward depth camera.

    Same mounting as PX4's x500_mono_cam_down (down camera) and x500_depth
    (OAK-D Lite stereo depth), at resolutions a CPU renderer can keep up with.
    Sensor topics are fixed (not world-scoped) so the bridge never changes:
    /dtp/cam_down/image, /dtp/cam_down/camera_info, /dtp/cam_fwd/depth,
    /dtp/cam_fwd/camera_info.
    """
    d, z = DOWN_CAM, DEPTH_CAM
    noise = (f"<noise><type>gaussian</type><mean>0</mean><stddev>{camera_noise_std:.4f}</stddev></noise>"
             if camera_noise_std > 0 else "")
    inertial = ("<inertial><mass>0.01</mass><inertia><ixx>1e-5</ixx><ixy>0</ixy><ixz>0</ixz>"
                "<iyy>1e-5</iyy><iyz>0</iyz><izz>1e-5</izz></inertia></inertial>")
    sdf = f"""<?xml version='1.0'?>
<sdf version='1.9'>
  <model name='{VEHICLE_MODEL}'>
    <self_collide>false</self_collide>
    <include merge='true'><uri>model://x500</uri></include>
    <link name='cam_down_link'>
      <pose>0 0 .10 0 1.5707 0</pose>
      {inertial}
      <sensor name='cam_down' type='camera'>
        <gz_frame_id>cam_down_link</gz_frame_id>
        <topic>dtp/cam_down/image</topic>
        <camera>
          <horizontal_fov>{d['hfov']}</horizontal_fov>
          <image><width>{d['width']}</width><height>{d['height']}</height></image>
          <clip><near>0.1</near><far>500</far></clip>
          {noise}
        </camera>
        <always_on>1</always_on>
        <update_rate>{d['rate']}</update_rate>
      </sensor>
    </link>
    <joint name='cam_down_joint' type='fixed'><parent>base_link</parent><child>cam_down_link</child></joint>
    <link name='cam_fwd_link'>
      <pose>.12 .03 .242 0 0 0</pose>
      {inertial}
      <sensor name='cam_fwd_depth' type='depth_camera'>
        <gz_frame_id>cam_fwd_link</gz_frame_id>
        <topic>dtp/cam_fwd/depth</topic>
        <camera>
          <horizontal_fov>{z['hfov']}</horizontal_fov>
          <image><width>{z['width']}</width><height>{z['height']}</height><format>R_FLOAT32</format></image>
          <clip><near>{z['near']}</near><far>{z['far']}</far></clip>
        </camera>
        <always_on>1</always_on>
        <update_rate>{z['rate']}</update_rate>
      </sensor>
    </link>
    <joint name='cam_fwd_joint' type='fixed'><parent>base_link</parent><child>cam_fwd_link</child></joint>
  </model>
</sdf>
"""
    mdir = os.path.join(out_dir, "models", VEHICLE_MODEL)
    os.makedirs(mdir, exist_ok=True)
    with open(os.path.join(mdir, "model.config"), "w") as f:
        f.write(f"<?xml version='1.0'?><model><name>{VEHICLE_MODEL}</name><version>1.0</version>"
                f"<sdf version='1.9'>model.sdf</sdf></model>")
    with open(os.path.join(mdir, "model.sdf"), "w") as f:
        f.write(sdf)
    return os.path.join(out_dir, "models")


def write_world(spec: ScenarioSpec, out_dir: str, include_vehicle: bool = True) -> str:
    """Write ``<out_dir>/<world_name>.sdf`` and its textures; return the SDF path."""
    os.makedirs(out_dir, exist_ok=True)
    tex_dir = os.path.join(out_dir, "textures")
    os.makedirs(tex_dir, exist_ok=True)
    textures = {}
    for pad in [spec.target] + spec.decoys:
        if pad.marker_id not in textures:
            textures[pad.marker_id] = marker_texture(
                os.path.abspath(os.path.join(tex_dir, f"aruco_{pad.marker_id}.png")), pad.marker_id,
                spec.dictionary)
    w = spec.weather
    el, az = math.radians(w.sun_elevation_deg), math.radians(w.sun_azimuth_deg)
    sun_dir = (-math.cos(el) * math.cos(az), -math.cos(el) * math.sin(az), -math.sin(el))
    si = w.sun_intensity
    parts = [
        "<?xml version='1.0'?>",
        "<sdf version='1.9'>",
        f"<world name='{spec.world_name}'>",
        "<physics type='ode'><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor>"
        "<real_time_update_rate>250</real_time_update_rate></physics>",
        # Earth field at the world origin (Zurich) per the WMM that PX4's EKF uses:
        # declination ~3.2 deg E, inclination ~63 deg. PX4's stock worlds use a field with
        # ~14.6 deg declination, which leaves the EKF heading ~11 deg off and smears
        # every forward depth point sideways.
        "<gravity>0 0 -9.8</gravity><magnetic_field>1.22e-06 2.177e-05 -4.28e-05</magnetic_field>",
        "<atmosphere type='adiabatic'/>",
        f"<scene><grid>false</grid><ambient>{w.ambient} {w.ambient} {w.ambient} 1</ambient>"
        "<background>0.7 0.75 0.8 1</background><shadows>true</shadows></scene>",
        "<light type='directional' name='sun'><cast_shadows>true</cast_shadows><pose>0 0 50 0 0 0</pose>"
        f"<diffuse>{0.9 * si:.3f} {0.9 * si:.3f} {0.85 * si:.3f} 1</diffuse><specular>0.2 0.2 0.2 1</specular>"
        f"<direction>{sun_dir[0]:.4f} {sun_dir[1]:.4f} {sun_dir[2]:.4f}</direction>"
        "<attenuation><range>1000</range><constant>0.9</constant><linear>0.01</linear><quadratic>0.001</quadratic></attenuation>"
        "</light>",
        "<model name='ground_plane'><static>true</static><link name='link'>"
        "<collision name='collision'><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry></collision>"
        "<visual name='visual'><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>"
        f"{_material((0.55, 0.55, 0.53) if spec.environment == 'indoor' else (0.42, 0.5, 0.36))}"
        "</visual></link></model>",
        _pad_sdf("target_pad", spec.target, textures[spec.target.marker_id]),
    ]
    for i, d in enumerate(spec.decoys):
        parts.append(_pad_sdf(f"decoy_pad{i}", d, textures[d.marker_id]))
    for i, o in enumerate(spec.obstacles):
        parts.append(_obstacle_sdf(i, o))
    if spec.environment == "indoor":
        parts.append(_indoor_lights(spec))
    if include_vehicle:
        write_vehicle(out_dir, w.camera_noise_std)
        parts.append(f"<include><uri>model://{VEHICLE_MODEL}</uri><name>{VEHICLE_INSTANCE}</name>"
                     "<pose>0 0 0.25 0 0 0</pose></include>")
    parts += [
        "<spherical_coordinates><surface_model>EARTH_WGS84</surface_model>"
        "<world_frame_orientation>ENU</world_frame_orientation>"
        "<latitude_deg>47.397971057728974</latitude_deg><longitude_deg>8.546163739800146</longitude_deg>"
        "<elevation>0</elevation></spherical_coordinates>",
        "</world>",
        "</sdf>",
    ]
    path = os.path.join(out_dir, f"{spec.world_name}.sdf")
    with open(path, "w") as f:
        f.write("\n".join(parts))
    with open(os.path.join(out_dir, f"{spec.world_name}.json"), "w") as f:
        json.dump(spec.to_dict(), f, indent=1)
    return path


def _indoor_lights(spec: ScenarioSpec) -> str:
    """Grid of ceiling point lights over the obstacles' extent (the sun is dimmed indoors)."""
    xs = [o.x for o in spec.obstacles if o.role == "wall"] or [0.0]
    ys = [o.y for o in spec.obstacles if o.role == "wall"] or [0.0]
    out = []
    k = 0
    for x in np.arange(min(xs) + 3, max(xs) - 1, 6.0):
        for y in np.arange(min(ys) + 3, max(ys) - 1, 6.0):
            out.append(f"<light type='point' name='lamp{k}'><pose>{x:.1f} {y:.1f} 5.6 0 0 0</pose>"
                       "<diffuse>0.8 0.8 0.75 1</diffuse><specular>0.1 0.1 0.1 1</specular>"
                       "<attenuation><range>14</range><constant>0.3</constant><linear>0.05</linear>"
                       "<quadratic>0.005</quadratic></attenuation><cast_shadows>false</cast_shadows></light>")
            k += 1
    return "\n".join(out)


# --------------------------------------------------------------------------- geometry for scoring

def distance_to_obstacle(o: Obstacle, p: Sequence[float]) -> float:
    """Euclidean distance from world point ``p`` (ENU) to the obstacle's solid."""
    x, y, z = (float(v) for v in p)
    if o.kind == "box":
        c, s = math.cos(-o.yaw), math.sin(-o.yaw)
        lx, ly = c * (x - o.x) - s * (y - o.y), s * (x - o.x) + c * (y - o.y)
        dx = max(abs(lx) - o.size_x / 2, 0.0)
        dy = max(abs(ly) - o.size_y / 2, 0.0)
        dz = max(z - o.height, -z, 0.0)
        return math.sqrt(dx * dx + dy * dy + dz * dz)
    r_xy = math.hypot(x - o.x, y - o.y)
    if o.kind == "cylinder":
        dr = max(r_xy - o.size_x / 2, 0.0)
        dz = max(z - o.height, -z, 0.0)
        return math.hypot(dr, dz)
    crown_r = o.crown_d() / 2
    trunk_h = o.height - crown_r
    dr = max(r_xy - o.size_x / 2, 0.0)
    dz = max(z - trunk_h, -z, 0.0)
    d_trunk = math.hypot(dr, dz)
    d_crown = max(math.sqrt(r_xy ** 2 + (z - trunk_h) ** 2) - crown_r, 0.0)
    return min(d_trunk, d_crown)


def min_obstacle_distance(spec: ScenarioSpec, p: Sequence[float]) -> Tuple[float, int]:
    best, idx = float("inf"), -1
    for i, o in enumerate(spec.obstacles):
        d = distance_to_obstacle(o, p)
        if d < best:
            best, idx = d, i
    return best, idx
