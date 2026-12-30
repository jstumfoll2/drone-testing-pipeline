"""Run one scored landing scenario end to end in SITL and write its result JSON.

  ros2 run dtp_test run_scenario --map 0 --scenario 1 --version v1 --out results/
  ros2 run dtp_test run_scenario --spec my_spec.json --version v3 --out results/

Steps:
  1. Generate the scenario world (obstacles, target and decoy pads, weather) and
     the dtp_x500 vehicle into a run directory.
  2. Start Gazebo (server only, headless rendering) with PX4's server config,
     the XRCE-DDS agent, PX4 SITL attached to the world's vehicle, the ROS-Gazebo
     bridge, the marker detector and the landing node for the chosen version.
  3. While it flies: record the ground-truth vehicle pose from Gazebo and apply
     wind (steady plus gusts) as a force on the vehicle.
  3b. With ``--record``, record the flight to an MCAP bag (runs/<name>/bag):
     PX4 state, setpoints, detections, landing state and result, optionally
     the camera images (``--record-images``). Replay with ``ros2 bag play``,
     inspect in Foxglove, or summarise with ``ros2 run dtp_test flight_report``.
  4. Stop when the landing node reports, on collision, or on timeout (sim time),
     then score the run (``dtp_test.scoring``) and write ``<name>_<version>_r<run>.json``.

Needs PX4 built (scripts/setup_px4.sh) and the workspace built and sourced.
"""

from __future__ import annotations

import argparse
import glob
import json
import math
import os
import random
import shutil
import signal
import subprocess
import sys
import threading
import time
from typing import List, Optional

from dtp_test import compute_cap
from dtp_test.hil import load_profile
from dtp_test.indoor import INDOOR_TESTS, generate_indoor_scenario, judge
from dtp_test.scoring import VEHICLE_RADIUS_M, score_run
from dtp_test.worldgen import (VEHICLE_INSTANCE, ScenarioSpec, generate_scenario,
                               min_obstacle_distance, write_world)

# Topics recorded with --record (the flight record of the paper's data logging step).
RECORD_TOPICS = [
    "/clock", "/dtp/landing/state", "/dtp/landing/result", "/dtp/marker/pose",
    "/dtp/marker/detections", "/dtp/cam_down/camera_info",
]
# PX4 topics, with or without a message-version suffix (vehicle_status_v1, ...)
RECORD_PX4_REGEX = (r"/fmu/(out/(vehicle_status|vehicle_local_position|vehicle_attitude|"
                    r"vehicle_land_detected|failsafe_flags|battery_status|sensor_combined|"
                    r"vehicle_gps_position|vehicle_global_position)|"
                    r"in/(trajectory_setpoint|vehicle_command|offboard_control_mode))(_v[0-9]+)?")
IMAGE_TOPICS = ["/dtp/cam_down/image_raw", "/dtp/cam_fwd/depth"]

PX4_PARAMS = {
    "NAV_DLL_ACT": 0,  # no GCS in automated runs
    "COM_RCL_EXCEPT": 4,  # no RC: don't failsafe in offboard
    "NAV_RCL_ACT": 0,
    "COM_OF_LOSS_T": 2.0,
    "MPC_XY_VEL_MAX": 5.0,
    # The SITL "CPU load" is the host's; a busy CI runner or laptop must not block arming.
    "COM_CPU_MAX": -1.0,
}


class GroundTruth:
    """Subscribes to Gazebo pose info and keeps the vehicle trajectory (sim time)."""

    def __init__(self, world: str, model: str) -> None:
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node

        self.model = model
        self.lock = threading.Lock()
        self.traj: List[tuple] = []
        self.sim_time = 0.0
        self.node = Node()
        self.node.subscribe(Pose_V, f"/world/{world}/dynamic_pose/info", self._on_poses)

    def _on_poses(self, msg) -> None:
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        for p in msg.pose:
            if p.name == self.model:
                with self.lock:
                    self.sim_time = t
                    if not self.traj or t - self.traj[-1][0] >= 0.05:
                        self.traj.append((t, p.position.x, p.position.y, p.position.z))
                return

    def snapshot(self):
        with self.lock:
            return list(self.traj), self.sim_time


class Wind:
    """Wind as a persistent force on the vehicle body: F = k * v_rel^2 along the wind.

    k = 0.5 * rho * Cd * A with A about 0.07 m^2 and Cd about 1.0 for an x500 with payload.
    Gusts are a random walk around the mean, refreshed every half second.
    """

    K = 0.5 * 1.225 * 1.0 * 0.07

    def __init__(self, world: str, model: str, mean: float, direction: float, gust: float, seed: int):
        from gz.msgs10.entity_pb2 import Entity
        from gz.msgs10.entity_wrench_pb2 import EntityWrench
        from gz.transport13 import Node

        self.EntityWrench = EntityWrench
        self.Entity = Entity
        self.node = Node()
        # Persistent wrenches add up in ApplyLinkWrench, so clear before each update.
        self.pub = self.node.advertise(f"/world/{world}/wrench/persistent", EntityWrench)
        self.clear = self.node.advertise(f"/world/{world}/wrench/clear", Entity)
        self.target = f"{model}::base_link"
        self.mean, self.dir, self.gust = mean, direction, gust
        self.rng = random.Random(seed)
        self.speed = mean

    def update(self) -> None:
        if self.mean <= 0.05:
            return
        self.speed += 0.3 * (self.mean - self.speed) + self.rng.gauss(0.0, self.gust * 0.5)
        self.speed = max(0.0, self.speed)
        f = self.K * self.speed ** 2
        clr = self.Entity()
        clr.name = self.target
        clr.type = 3  # LINK
        self.clear.publish(clr)
        msg = self.EntityWrench()
        msg.entity.name = self.target
        msg.entity.type = 3  # LINK
        msg.wrench.force.x = f * math.cos(self.dir)
        msg.wrench.force.y = f * math.sin(self.dir)
        self.pub.publish(msg)


def _spawn(cmd, log, env=None, cwd=None):
    return subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, env=env, cwd=cwd,
                            start_new_session=True)


INDOOR_PX4_PARAMS = {
    "EKF2_GPS_CTRL": 0,  # no GPS indoors
    "EKF2_EV_CTRL": 11,  # fuse external vision: horizontal + vertical position, yaw
    "EKF2_HGT_REF": 3,  # height from vision
    "EKF2_MAG_TYPE": 5,  # no magnetometer fusion (steel racks); yaw from mocap
    "EKF2_EV_DELAY": 0.0,
}


def _indoor_extras(spec: ScenarioSpec, traj, run_dir: str) -> dict:
    out: dict = {}
    if spec.geofence:
        x0, x1, y0, y1, zmax = spec.geofence
        v = 0.0
        for _, x, y, z in traj:
            dx, dy, dz = max(x0 - x, 0.0, x - x1), max(y0 - y, 0.0, y - y1), max(z - zmax, 0.0)
            v = max(v, math.sqrt(dx * dx + dy * dy + dz * dz))
        out["max_fence_violation_m"] = round(v, 3)
    p = os.path.join(run_dir, "safety.log")
    if os.path.exists(p):
        with open(p) as f:
            for ln in f:
                if "SAFETY kill_latency_s" in ln:
                    out["kill_latency_s"] = float(ln.rsplit(" ", 1)[1])
    return out


def _fault_cmd(build: str, f) -> List[str]:
    """PX4 shell command for one injected fault.

    PX4's ``failure`` command only gets an acknowledgement in gz SITL for motors
    and the simulated battery; a GPS failure times out and changes nothing. GPS
    loss is therefore simulated the way PX4's gz bridge allows: SIM_GPS_USED < 4
    makes it publish "no fix" (0 satellites), and the default 10 restores the fix.
    """
    if f.unit == "gps" and f.kind in ("off", "ok"):
        return [os.path.join(build, "bin", "px4-param"), "set", "SIM_GPS_USED", "0" if f.kind == "off" else "10"]
    return [os.path.join(build, "bin", "px4-failure"), f.unit, f.kind, "-i", str(f.instance)]


def _flat(windows) -> str:
    """[(start, dur), ...] -> ROS list parameter text (a no-op window if empty)."""
    vals = [v for w in windows for v in w] or [0.0, 0.0]
    return "[" + ", ".join(f"{float(v):.2f}" for v in vals) + "]"


def _stop(procs) -> None:
    for p in procs:
        if p.poll() is None:
            try:
                os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
    deadline = time.time() + 8
    for p in procs:
        try:
            p.wait(timeout=max(0.1, deadline - time.time()))
        except subprocess.TimeoutExpired:
            try:
                os.killpg(p.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


def run(spec: ScenarioSpec, version: str, run_idx: int, out_dir: str, px4_dir: str,
        timeout_s: float, keep: bool, record: str = "", hil: str = "", detector: str = "aruco") -> dict:
    """``record``: "" (off), "state" (no images) or "images" (also camera and depth frames).
    ``hil``: simulated-HIL profile (preset name or JSON path, see dtp_test.hil); "" = SIL.
    ``detector``: "aruco" (the campaign baseline) or "learned" (CNN candidates + ArUco decode)."""
    profile = load_profile(hil)
    name = f"{spec.name}_{version}_r{run_idx}"
    run_dir = os.path.abspath(os.path.join(out_dir, "runs", name))
    shutil.rmtree(run_dir, ignore_errors=True)
    os.makedirs(run_dir)
    world_sdf = write_world(spec, run_dir)
    world = spec.world_name
    logs = {k: open(os.path.join(run_dir, f"{k}.log"), "w") for k in
            ("gz", "px4", "agent", "bridge", "detector", "landing", "record", "link", "faults",
             "mocap", "safety", "preflight")}
    indoor = spec.environment == "indoor"

    build = os.path.join(px4_dir, "build", "px4_sitl_default")
    env = dict(os.environ)
    env.update({
        "GZ_IP": "127.0.0.1",
        "GZ_SIM_RESOURCE_PATH": ":".join(filter(None, [
            os.environ.get("GZ_SIM_RESOURCE_PATH", ""), os.path.join(px4_dir, "Tools/simulation/gz/models"),
            os.path.join(px4_dir, "Tools/simulation/gz/worlds"), os.path.join(run_dir, "models"), run_dir])),
        "GZ_SIM_SYSTEM_PLUGIN_PATH": ":".join(filter(None, [
            os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", ""),
            os.path.join(build, "src/modules/simulation/gz_plugins")])),
        "GZ_SIM_SERVER_CONFIG_PATH": os.path.join(px4_dir, "src/modules/simulation/gz_bridge/server.config"),
        "PYTHONNOUSERSITE": "1",
        "ROS_DOMAIN_ID": os.environ.get("ROS_DOMAIN_ID", "0"),
    })
    procs = []
    started = time.time()
    result: dict = {"name": name, "scenario": spec.name, "version": version, "run": run_idx, "detector": detector,
                    "adverse": spec.weather.adverse}
    if profile.name != "sil":
        result["hil"] = profile.to_dict()
    params = dict(PX4_PARAMS)
    if profile.px4_faults:
        params["SYS_FAILURE_EN"] = 1
    if indoor:
        params.update(INDOOR_PX4_PARAMS)
    link_stats = os.path.join(run_dir, "link_stats.json")
    try:
        procs.append(_spawn(["gz", "sim", "-r", "-s", "--headless-rendering", "-v", "2", world_sdf],
                            logs["gz"], env))
        if profile.link_active:
            # PX4 -> 8888 (link emulator) -> 8890 (agent): the FC <-> companion link.
            lp = profile.link
            procs.append(_spawn(["MicroXRCEAgent", "udp4", "-p", "8890"], logs["agent"], env))
            procs.append(_spawn([sys.executable, "-m", "dtp_test.link_emulator", "--listen", "8888",
                                 "--forward", "8890", "--delay-ms", str(lp.delay_ms), "--jitter-ms",
                                 str(lp.jitter_ms), "--loss", str(lp.loss), "--seed", str(run_idx),
                                 "--stats", link_stats]
                                + [a for o in lp.outages for a in ("--outage", f"{o[0]}:{o[1]}")],
                                logs["link"], env))
        else:
            procs.append(_spawn(["MicroXRCEAgent", "udp4", "-p", "8888"], logs["agent"], env))
        # Wait for the world, then start PX4 attached to the world's vehicle.
        for _ in range(120):
            out = subprocess.run(["gz", "service", "-i", "--service", f"/world/{world}/scene/info"],
                                 capture_output=True, text=True, env=env).stdout
            if "Service providers" in out:
                break
            time.sleep(1)
        else:
            raise RuntimeError("Gazebo world did not come up")
        rootfs = os.path.join(build, "rootfs")
        for f in glob.glob(os.path.join(rootfs, "parameters*.bson")) + glob.glob(os.path.join(rootfs, "dataman")):
            os.remove(f)
        px4_env = dict(env, PX4_SYS_AUTOSTART="4001", PX4_SIM_MODEL="gz_x500",
                       PX4_GZ_MODEL_NAME=VEHICLE_INSTANCE, PX4_GZ_WORLD=world, HEADLESS="1")
        procs.append(_spawn([os.path.join(build, "bin", "px4"), "-d"], logs["px4"], px4_env, rootfs))

        gt = GroundTruth(world, VEHICLE_INSTANCE)
        if indoor:  # no GPS: motion capture feeds PX4's EKF (external vision)
            procs.append(_spawn(["ros2", "run", "dtp_test", "mocap_bridge", "--ros-args",
                                 "-p", f"world:={world}", "-p", f"model:={VEHICLE_INSTANCE}",
                                 "-p", "use_sim_time:=true"], logs["mocap"], env))
        w = spec.weather
        wind = Wind(world, VEHICLE_INSTANCE, w.wind_mps, w.wind_dir_rad, w.gust_mps,
                    seed=hash((spec.name, run_idx)) & 0xFFFF)

        # Set PX4 parameters; re-check until they stick (the airframe script's
        # set-default calls can run after our first attempt).
        param_bin = os.path.join(build, "bin", "px4-param")
        stable = 0
        for _ in range(120):
            mismatched = 0
            for k, v in params.items():
                cur = subprocess.run([param_bin, "show", "-q", k], cwd=rootfs, env=env,
                                     capture_output=True, text=True).stdout.strip()
                try:
                    same = cur != "" and abs(float(cur) - float(v)) < 1e-6
                except ValueError:
                    same = False
                if not same:
                    mismatched += 1
                    subprocess.run([param_bin, "set", k, str(v)], cwd=rootfs, env=env, capture_output=True)
            stable = stable + 1 if mismatched == 0 else 0
            if stable >= 3:
                break
            time.sleep(1)
        else:
            raise RuntimeError("could not set PX4 parameters")

        bridge = ["ros2", "run", "ros_gz_bridge", "parameter_bridge",
                  "/dtp/cam_down/image@sensor_msgs/msg/Image[gz.msgs.Image",
                  "/dtp/cam_down/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                  "/dtp/cam_fwd/depth@sensor_msgs/msg/Image[gz.msgs.Image",
                  "/dtp/cam_fwd/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                  "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                  "--ros-args", "-r", "/dtp/cam_down/image:=/dtp/cam_down/image_raw"]
        procs.append(_spawn(bridge, logs["bridge"], env))
        t = spec.target
        cam_topic = "/dtp/cam_down/image_raw"
        cam = profile.camera
        loss_s = {"marker_loss_short": 3.0, "marker_loss_long": 12.0}.get(spec.test) if indoor else None
        if cam.active or loss_s:
            cam_topic = "/dtp/cam_down/image_hil"
            procs.append(_spawn([
                "ros2", "run", "dtp_test", "sensor_faults", "--ros-args", "-p", "use_sim_time:=true",
                "-p", f"latency_ms:={cam.latency_ms}", "-p", f"drop:={cam.drop}", "-p", f"seed:={run_idx}",
                "-p", f"freeze:={_flat(cam.freeze)}", "-p", f"blackout:={_flat(cam.blackout)}",
                # short: dark 3 s mid-descent; long: dark 12 s from the start of the search
                *(["-p", f"blackout_on_state:={'descent' if loss_s < 5 else 'search'}",
                   "-p", f"blackout_after_s:={1.0 if loss_s < 5 else 0.0}",
                   "-p", f"blackout_dur_s:={loss_s}"] if loss_s else []),
                "-r", "in:=/dtp/cam_down/image_raw", "-r", f"out:={cam_topic}"], logs["faults"], env))
        cap = (lambda cmd: compute_cap.wrap(cmd, profile.compute)[0]) if profile.compute != "none" else (lambda c: c)
        if profile.compute != "none":
            result["compute_cap"] = compute_cap.wrap(["true"], profile.compute)[1]
        procs.append(_spawn(cap([
            "ros2", "run", "dtp_perception", "marker_detector", "--ros-args",
            "-p", "use_sim_time:=true", "-p", f"marker_length_m:={t.length_m}",
            "-p", f"target_id:={t.marker_id}", "-p", f"dictionary:={spec.dictionary}",
            "-p", f"enhance:={'true' if version in ('v2', 'v3') else 'false'}",
            "-p", f"detector:={detector}",
            "-r", f"image:={cam_topic}", "-r", "camera_info:=/dtp/cam_down/camera_info",
            "-r", "marker_pose:=/dtp/marker/pose", "-r", "marker_detections:=/dtp/marker/detections"]),
            logs["detector"], env))
        if indoor and spec.geofence:
            x0, x1, y0, y1, zmax = spec.geofence
            procs.append(_spawn(["ros2", "run", "dtp_test", "safety_monitor", "--ros-args",
                                 "-p", "use_sim_time:=true",
                                 "-p", f"fence_ned:=[{y0:.2f}, {y1:.2f}, {x0:.2f}, {x1:.2f}, {zmax:.2f}]"],
                                logs["safety"], env))
        if indoor:
            pf_json = os.path.join(run_dir, "preflight.json")
            pf = subprocess.run(["ros2", "run", "dtp_test", "preflight", "--ros-args", "-p", "use_sim_time:=true",
                                 "-p", "require_mocap:=true", "-p", "require_px4_checks:=false", "-p", f"require_safety:={'true' if spec.geofence else 'false'}",
                                 "-p", "timeout_s:=120.0", "-p", f"json_out:={pf_json}"],
                                stdout=logs["preflight"], stderr=subprocess.STDOUT, env=env, timeout=200)
            with open(pf_json) as f:
                result["preflight"] = json.load(f)
            if pf.returncode != 0:
                raise RuntimeError("pre-flight checklist: NO-GO " + ", ".join(
                    i["name"] for i in result["preflight"]["items"] if not i["passed"]))
        gx, gy = spec.gps_estimate
        landing = _spawn(cap([
            "ros2", "run", "dtp_landing", "landing", "--ros-args",
            "-p", "use_sim_time:=true", "-p", f"version:={version}",
            "-p", f"target_enu:=[{gx:.3f}, {gy:.3f}, 0.0]",
            "-p", f"cruise_alt_m:={spec.cruise_alt_m}", "-p", f"search_alt_m:={spec.search_alt_m}",
            # Indoors: hold centre to 4 cm and descend under our control to 0.5 m (5 cm gate).
            *(["-p", "wait_for_px4_checks:=false", "-p", "centre_tolerance_m:=0.04",
               "-p", "final_descent_alt_m:=0.5", "-p", "descent_step_m:=0.5",
               # the site is surveyed to ~0.2 m indoors: search tight, away from the racks
               "-p", "spiral_max_radius_m:=1.0", "-p", "spiral_step_m:=0.5"] if indoor else []),
            "-p", f"mission_timeout_s:={timeout_s}",
            "-p", f"map_dump_path:={os.path.join(run_dir, 'map.json')}"]), logs["landing"], env)
        procs.append(landing)
        if record:
            bag = os.path.join(run_dir, "bag")
            shutil.rmtree(bag, ignore_errors=True)
            topics = RECORD_TOPICS + (IMAGE_TOPICS if record == "images" else [])
            procs.append(_spawn(["ros2", "bag", "record", "-s", "mcap", "-o", bag,
                                 "--use-sim-time", "--regex", RECORD_PX4_REGEX, "--topics", *topics],
                                logs["record"], env))
            result["bag"] = bag

        # Fly.
        sim_start = None
        collided_at = None
        last_wind = 0.0
        stop_reason = "timeout"
        pending_faults = sorted(profile.px4_faults, key=lambda f: f.at_s)
        fault_log: list = []
        kill_sent = None
        high_since = None
        wall_limit = timeout_s * 8 + 300  # guard against a stalled simulator
        gz_proc = procs[0]
        last_sim, last_sim_wall = -1.0, time.time()
        while time.time() - started < wall_limit:
            time.sleep(0.25)
            traj, now = gt.snapshot()
            if gz_proc.poll() is not None:
                stop_reason = "simulator crashed"
                break
            if now != last_sim:
                last_sim, last_sim_wall = now, time.time()
            elif time.time() - last_sim_wall > 60 and now > 0:
                stop_reason = "simulator stalled"
                break
            if now <= 0:
                continue
            if sim_start is None:
                sim_start = now
            while pending_faults and now - sim_start >= pending_faults[0].at_s:
                f = pending_faults.pop(0)
                out = subprocess.run(_fault_cmd(build, f), cwd=os.path.join(build, "rootfs"),
                                     env=env, capture_output=True, text=True)
                fault_log.append({"at_s": round(now - sim_start, 1), "unit": f.unit, "kind": f.kind,
                                  "rc": out.returncode,
                                  **({"msg": (out.stdout + out.stderr).strip()[-300:]} if out.returncode else {})})
            if indoor and spec.test == "kill_switch" and kill_sent is None and traj:
                high_since = (high_since or now) if traj[-1][3] > 2.0 else None
                if high_since is not None and now - high_since > 2.0:
                    kill_sent = now
                    subprocess.Popen(["ros2", "topic", "pub", "--once", "/dtp/safety/kill", "std_msgs/msg/Empty",
                                      "{}"], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            if now - last_wind >= 0.5:
                wind.update()
                last_wind = now
            if traj and collided_at is None and traj[-1][3] > 0.3:
                d, _ = min_obstacle_distance(spec, traj[-1][1:])
                if d < VEHICLE_RADIUS_M:
                    collided_at = now
            if collided_at is not None and now - collided_at > 3.0:
                stop_reason = "collision"
                break
            if landing.poll() is not None:
                stop_reason = "landing node exited"
                # let the vehicle settle on the ground
                settle = now
                while gt.snapshot()[1] - settle < 2.0 and time.time() - started < wall_limit:
                    time.sleep(0.2)
                if indoor:  # a safety abort hands over to the monitor: wait for it to land
                    while gt.snapshot()[1] - settle < 45.0 and time.time() - started < wall_limit:
                        tr = gt.snapshot()[0]
                        if tr and tr[-1][3] < 0.3 and (len(tr) < 20 or math.dist(tr[-1][1:], tr[-20][1:]) < 0.1):
                            break
                        time.sleep(0.5)
                break
            if now - sim_start > timeout_s + 60:
                break

        traj, now = gt.snapshot()
        mission = None
        logs["landing"].flush()
        with open(os.path.join(run_dir, "landing.log")) as f:
            for line in f:
                if "RESULT " in line:
                    try:
                        mission = json.loads(line.split("RESULT ", 1)[1].strip())
                    except json.JSONDecodeError:
                        pass
        landed = bool(traj) and traj[-1][3] < 0.4 and (
            len(traj) < 20 or math.dist(traj[-1][1:], traj[-20][1:]) < 0.2)
        score = score_run(spec, traj, landed, None if mission is None else mission.get("mission_ok"),
                          success_radius=spec.success_radius_m)
        if stop_reason.startswith("simulator") and score.outcome != "collision":
            # Physics blew up for a reason other than a collision we can see: not a landing result.
            result["error"] = f"{stop_reason} at sim {now - (sim_start or now):.1f}s"
        result.update({
            "stop_reason": stop_reason,
            "sim_duration_s": round(now - (sim_start or now), 1),
            "wall_duration_s": round(time.time() - started, 1),
            "rtf": round((now - (sim_start or now)) / max(1e-6, time.time() - started), 3),
            "score": score.to_dict(),
            **(_indoor_extras(spec, traj, run_dir) if indoor else {}),
            **({"px4_faults_injected": fault_log} if profile.px4_faults else {}),
            "mission": mission,
            "spec": spec.to_dict(),
        })
        with open(os.path.join(run_dir, "trajectory.csv"), "w") as f:
            f.write("t,x,y,z\n")
            for row in traj[::4]:
                f.write(",".join(f"{v:.3f}" for v in row) + "\n")
    except Exception as exc:  # report infrastructure failures as such, not as landing failures
        result.update({"error": f"{type(exc).__name__}: {exc}"})
    finally:
        _stop(procs[::-1])
        subprocess.run(["pkill", "-9", "-f", "bin/px4"], capture_output=True)
        for f in logs.values():
            f.close()
    if profile.name != "sil":
        if os.path.exists(link_stats):
            with open(link_stats) as f:
                result["link_stats"] = json.load(f)
        with open(os.path.join(run_dir, "faults.log")) as f:
            lines = [ln for ln in f if "FAULTS {" in ln]
        if lines:
            result["camera_fault_counts"] = json.loads(lines[-1].split("FAULTS ", 1)[1])

    if indoor and "score" in result:
        result["indoor"] = judge(spec, result)
    path = os.path.join(out_dir, f"{name}.json")
    with open(path, "w") as f:
        json.dump(result, f, indent=1)
    if not keep and "error" not in result:
        for f in glob.glob(os.path.join(run_dir, "textures")) + glob.glob(os.path.join(run_dir, "models")):
            shutil.rmtree(f, ignore_errors=True)
    return result


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--map", type=int, default=0)
    ap.add_argument("--scenario", type=int, default=0)
    ap.add_argument("--spec", help="scenario spec JSON instead of --map/--scenario")
    ap.add_argument("--version", default="v1", choices=["v1", "v2", "v3", "pld"], help="pld = PX4 precision-landing baseline")
    ap.add_argument("--run", type=int, default=0, help="repeat index (for the 3 runs per scenario)")
    ap.add_argument("--out", default="results/landing")
    ap.add_argument("--px4-dir", default=os.path.expanduser(os.environ.get("PX4_DIR", "~/PX4-Autopilot")))
    ap.add_argument("--timeout", type=float, default=240.0, help="mission timeout, sim seconds")
    ap.add_argument("--keep", action="store_true", help="keep generated textures/models")
    ap.add_argument("--indoor", type=int, default=None, help="indoor layout id (Phase 3) instead of --map")
    ap.add_argument("--test", default="landing", choices=INDOOR_TESTS, help="indoor test case")
    ap.add_argument("--field", type=int, default=None, help="randomised field flight index (Phase 4) instead of --map")
    ap.add_argument("--site", type=int, default=0, choices=[0, 1], help="field site: 0 open, 1 cluttered")
    ap.add_argument("--detector", default="aruco", choices=["aruco", "learned"])
    ap.add_argument("--hil", default="", help="simulated-HIL profile: preset name (dtp_test.hil.PRESETS) or JSON")
    ap.add_argument("--record", nargs="?", const="state", default="", choices=["", "state", "images"],
                    help="record an MCAP flight bag (state topics; 'images' adds camera frames)")
    a = ap.parse_args(argv)
    os.makedirs(a.out, exist_ok=True)
    hil = a.hil
    if a.spec:
        with open(a.spec) as f:
            spec = ScenarioSpec.from_dict(json.load(f))
    elif a.field is not None:
        from dtp_test.field import generate_field_scenario
        from dtp_test.hil import load_profile, with_faults
        spec, fp = generate_field_scenario(a.site, a.field)
        hil = with_faults(load_profile(a.hil), fp.px4_faults)
    else:
        spec = (generate_indoor_scenario(a.indoor, a.test) if a.indoor is not None
                else generate_scenario(a.map, a.scenario))
    res = run(spec, a.version, a.run, a.out, a.px4_dir, a.timeout, a.keep, a.record, hil, a.detector)
    s = res.get("score", {})
    print(f"[dtp] {res['name']}: {s.get('outcome', 'ERROR')} ({s.get('detail', res.get('error'))}) "
          f"err={s.get('landing_error_m')} sim={res.get('sim_duration_s')}s rtf={res.get('rtf')}")
    if "indoor" in res:
        print(f"[dtp] indoor test {res['indoor']['test']}: {'PASS' if res['indoor']['passed'] else 'FAIL'} "
              f"({res['indoor']['why']})")
    return 0 if "error" not in res else 2


if __name__ == "__main__":
    sys.exit(main())
