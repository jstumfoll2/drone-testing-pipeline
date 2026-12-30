"""Render a labelled marker-detection dataset from Gazebo (for the V2/V3 learned detector).

For each generated world (random pads, decoys, obstacles, light, camera noise) a
free-floating down-looking camera, identical to dtp_x500's, is moved to random
poses over the pads; every image is saved with the projected corners of every
marker in view (ground truth from the world, not from a detector).

  python3 tools/detector/render_dataset.py --worlds 40 --per-world 60 --out data/markers

Needs ROS 2 Jazzy sourced (Gazebo + gz-transport Python bindings) and the
workspace built (dtp_test.worldgen). Output: <out>/images/*.png + labels.jsonl.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import threading
import time

import cv2
import numpy as np

from dtp_test.worldgen import DOWN_CAM, Pad, generate_scenario, write_world

CAM_MODEL = "data_cam"


def camera_sdf(noise: float) -> str:
    d = DOWN_CAM
    n = (f"<noise><type>gaussian</type><mean>0</mean><stddev>{noise:.4f}</stddev></noise>"
         if noise > 0 else "")
    return (f"<model name='{CAM_MODEL}'><static>true</static><pose>0 0 10 0 1.5707 0</pose>"
            f"<link name='l'><sensor name='cam' type='camera'><topic>dtp/data/image</topic><camera>"
            f"<horizontal_fov>{d['hfov']}</horizontal_fov><image><width>{d['width']}</width>"
            f"<height>{d['height']}</height></image><clip><near>0.1</near><far>500</far></clip>{n}"
            f"</camera><always_on>1</always_on><update_rate>30</update_rate></sensor></link></model>")


def rot(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return rz @ ry @ rx


def project_pad(p: Pad, cam_pos, cam_rot, fx, cx, cy):
    """Pixel corners of the marker's black square (TL, TR, BR, BL in pad frame)."""
    h = p.length_m / 2
    c, s = math.cos(p.yaw), math.sin(p.yaw)
    pts = []
    for (a, b) in ((-h, h), (h, h), (h, -h), (-h, -h)):
        w = np.array([p.x + c * a - s * b, p.y + s * a + c * b, 0.02])
        q = cam_rot.T @ (w - cam_pos)  # gz camera frame: x forward, y left, z up
        if q[0] <= 0.1:
            return None
        pts.append((cx - fx * q[1] / q[0], cy - fx * q[2] / q[0]))
    return np.array(pts)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--worlds", type=int, default=40)
    ap.add_argument("--per-world", type=int, default=60)
    ap.add_argument("--out", default="data/markers")
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--px4-dir", default=os.path.expanduser(os.environ.get("PX4_DIR", "~/PX4-Autopilot")))
    a = ap.parse_args()

    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.image_pb2 import Image
    from gz.msgs10.pose_pb2 import Pose
    from gz.transport13 import Node

    os.makedirs(os.path.join(a.out, "images"), exist_ok=True)
    labels = open(os.path.join(a.out, "labels.jsonl"), "a")
    rng = np.random.default_rng(a.seed)
    d = DOWN_CAM
    fx = (d["width"] / 2) / math.tan(d["hfov"] / 2)
    cx, cy = d["width"] / 2, d["height"] / 2
    # PX4's server config brings the Sensors system (cameras); stock gz defaults do not.
    env = dict(os.environ, GZ_IP="127.0.0.1", GZ_SIM_SERVER_CONFIG_PATH=os.path.join(
        a.px4_dir, "src/modules/simulation/gz_bridge/server.config"))
    node = Node()
    latest = {}
    cond = threading.Condition()

    def on_img(msg):
        with cond:
            latest["msg"] = msg
            cond.notify_all()

    node.subscribe(Image, "/dtp/data/image", on_img)
    count = 0
    for wi in range(a.worlds):
        spec = generate_scenario(1000 + wi, int(rng.integers(0, 1000)), adverse=bool(wi % 2))
        # More pads per image than in flight: every pad is a positive example.
        for k in range(int(rng.integers(2, 6))):
            r, th = rng.uniform(1.5, 9.0), rng.uniform(0, 2 * math.pi)
            spec.decoys.append(Pad(spec.target.x + r * math.cos(th), spec.target.y + r * math.sin(th),
                                   int(rng.integers(0, 50)), float(rng.choice([0.5, 1.0, 1.0, 1.5])),
                                   float(rng.uniform(0, 2 * math.pi)), True))
        spec.weather.camera_noise_std = float(rng.choice([0.0, 0.0, 0.02, 0.04, 0.07]))
        wdir = os.path.abspath(os.path.join(a.out, "worlds", spec.name + f"_{wi}"))
        sdf = write_world(spec, wdir, include_vehicle=False)
        txt = open(sdf).read().replace("</world>", camera_sdf(spec.weather.camera_noise_std) + "</world>")
        open(sdf, "w").write(txt)
        proc = subprocess.Popen(["gz", "sim", "-r", "-s", "--headless-rendering", "-v", "1", sdf], env=env,
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        try:
            t0 = time.time()
            while "msg" not in latest and time.time() - t0 < 60:
                time.sleep(0.5)
            pads = [spec.target] + spec.decoys
            for _ in range(a.per_world):
                tgt = pads[int(rng.integers(0, len(pads)))]
                alt = float(rng.uniform(1.2, 14.0))
                pos = np.array([tgt.x + rng.normal(0, 0.35 * alt), tgt.y + rng.normal(0, 0.3 * alt), alt])
                roll, pitch, yaw = rng.normal(0, 0.12), math.pi / 2 + rng.normal(0, 0.12), rng.uniform(-math.pi, math.pi)
                R = rot(roll, pitch, yaw)
                req = Pose()
                req.name = CAM_MODEL
                req.position.x, req.position.y, req.position.z = pos
                # quaternion from R
                qw = math.sqrt(max(1e-12, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
                req.orientation.w = qw
                req.orientation.x = (R[2, 1] - R[1, 2]) / (4 * qw)
                req.orientation.y = (R[0, 2] - R[2, 0]) / (4 * qw)
                req.orientation.z = (R[1, 0] - R[0, 1]) / (4 * qw)
                ok, _ = node.request(f"/world/{spec.world_name}/set_pose", req, Pose, Boolean, 2000)
                if not ok:
                    continue
                # wait for a frame rendered after the move
                with cond:
                    latest.pop("msg", None)
                    cond.wait_for(lambda: "msg" in latest, timeout=5)
                    cond.wait_for(lambda: False, timeout=0.12)
                    latest.pop("msg", None)
                    if not cond.wait_for(lambda: "msg" in latest, timeout=5):
                        continue
                    msg = latest["msg"]
                img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
                boxes = []
                for p in pads:
                    c = project_pad(p, pos, R, fx, cx, cy)
                    if c is None:
                        continue
                    if c[:, 0].max() < 0 or c[:, 0].min() > d["width"] or c[:, 1].max() < 0 or c[:, 1].min() > d["height"]:
                        continue
                    boxes.append({"id": p.marker_id, "corners": np.round(c, 1).tolist()})
                name = f"{wi:03d}_{count:05d}.png"
                cv2.imwrite(os.path.join(a.out, "images", name), cv2.cvtColor(img, cv2.COLOR_RGB2GRAY))
                labels.write(json.dumps({"image": name, "markers": boxes, "alt": round(alt, 2),
                                         "noise": spec.weather.camera_noise_std}) + "\n")
                labels.flush()
                count += 1
        finally:
            proc.terminate()
            try:
                proc.wait(10)
            except subprocess.TimeoutExpired:
                proc.kill()
        print(f"world {wi + 1}/{a.worlds}: {count} images", flush=True)


if __name__ == "__main__":
    main()
