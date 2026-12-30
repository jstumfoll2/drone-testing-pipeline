"""Learned marker detector for landing systems V2/V3 (stand-in for the paper's TPH-YOLO).

Two stages, both ROS-free:

1. A small CNN (``models/marker_net.onnx``, trained on Gazebo renders by
   ``tools/detector/train.py``) looks at the whole frame at half resolution and
   returns marker-centre heatmap peaks with an apparent size. It is robust to
   noise, blur, dim light and small, distant markers, where a fixed-threshold
   ArUco pass on the full frame fails.
2. Each candidate is cropped, upscaled and contrast-equalised, and ArUco
   decodes it there. A decoded crop gives the id and a full PnP pose, exactly
   like V1.

When a candidate cannot be decoded (too small, blurred) and no specific id is
required, the pose is approximated from the candidate's centre ray and the
range implied by its apparent size (``fx * L / side``). With a target id set,
undecoded candidates are dropped so look-alike decoys can never pass.

Runs on OpenCV's DNN module (no PyTorch or GPU on the vehicle). If the model
file is missing it falls back to the enhanced ArUco front end.
"""

from __future__ import annotations

import os
from typing import List, Optional, Sequence

import cv2
import numpy as np

from dtp_perception.aruco_core import ArucoPoseEstimator, MarkerObservation

IN_W, IN_H, STRIDE = 320, 240, 4


def default_model_path() -> str:
    """Installed share/models path when available, else the source tree copy."""
    try:
        from ament_index_python.packages import get_package_share_directory

        p = os.path.join(get_package_share_directory("dtp_perception"), "models", "marker_net.onnx")
        if os.path.exists(p):
            return p
    except Exception:  # noqa: BLE001 - not in a ROS environment
        pass
    return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "models", "marker_net.onnx")


def heat_peaks(heat: np.ndarray, size: np.ndarray, threshold: float, max_peaks: int = 12):
    """Local maxima of a stride-4 heatmap -> [(score, u_in, v_in, side_in_px)] in network-input pixels."""
    dil = cv2.dilate(heat, np.ones((3, 3), np.uint8))
    ys, xs = np.nonzero((heat >= dil) & (heat > threshold))
    out = []
    for y, x in zip(ys, xs):
        # sub-cell refinement from the 3x3 neighbourhood
        y0, y1, x0, x1 = max(0, y - 1), min(heat.shape[0], y + 2), max(0, x - 1), min(heat.shape[1], x + 2)
        w = heat[y0:y1, x0:x1]
        gy, gx = np.mgrid[y0:y1, x0:x1]
        cy, cx = float((w * gy).sum() / w.sum()), float((w * gx).sum() / w.sum())
        out.append((float(heat[y, x]), (cx + 0.5) * STRIDE, (cy + 0.5) * STRIDE, float(size[y, x]) * 10.0))
    out.sort(key=lambda t: -t[0])
    return out[:max_peaks]


class LearnedMarkerDetector(ArucoPoseEstimator):
    """Drop-in replacement for :class:`ArucoPoseEstimator` with a learned candidate stage."""

    def __init__(
        self,
        camera_matrix: Sequence[Sequence[float]],
        dist_coeffs: Sequence[float],
        marker_length_m: float,
        dictionary: str = "DICT_4X4_50",
        target_id: Optional[int] = None,
        model_path: Optional[str] = None,
        score_threshold: float = 0.35,
        approx_threshold: float = 0.6,
    ) -> None:
        super().__init__(camera_matrix, dist_coeffs, marker_length_m, dictionary, target_id, enhance=True)
        self.score_threshold = score_threshold
        self.approx_threshold = approx_threshold
        path = model_path or default_model_path()
        self.net = cv2.dnn.readNetFromONNX(path) if os.path.exists(path) else None
        self.model_path = path
        self.last_candidates: list = []

    @property
    def has_model(self) -> bool:
        return self.net is not None

    def candidates(self, gray: np.ndarray):
        """Network peaks in full-resolution pixels: [(score, u, v, side_px)]."""
        h, w = gray.shape
        x = cv2.resize(gray, (IN_W, IN_H), interpolation=cv2.INTER_AREA)
        self.net.setInput(cv2.dnn.blobFromImage(x, 1.0 / 255.0))
        heat, size = self.net.forward(["heat", "size"])
        sx, sy = w / IN_W, h / IN_H
        return [(s, u * sx, v * sy, side * (sx + sy) / 2) for s, u, v, side in
                heat_peaks(heat[0, 0], size[0, 0], self.score_threshold)]

    def _observation(self, marker_id: int, img_pts: np.ndarray) -> Optional[MarkerObservation]:
        ok, rvec, tvec = cv2.solvePnP(self._object_points, img_pts, self.camera_matrix,
                                      self.dist_coeffs, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            return None
        proj, _ = cv2.projectPoints(self._object_points, rvec, tvec, self.camera_matrix, self.dist_coeffs)
        err = float(np.mean(np.linalg.norm(proj.reshape(4, 2) - img_pts, axis=1)))
        return MarkerObservation(int(marker_id), img_pts, rvec.reshape(3), tvec.reshape(3), err)

    def _decode_crop(self, gray: np.ndarray, u: float, v: float, side: float):
        h, w = gray.shape
        half = max(16.0, 1.1 * side)
        x0, x1 = int(max(0, u - half)), int(min(w, u + half))
        y0, y1 = int(max(0, v - half)), int(min(h, v + half))
        if x1 - x0 < 8 or y1 - y0 < 8:
            return []
        crop = gray[y0:y1, x0:x1]
        scale = float(np.clip(160.0 / max(crop.shape), 1.0, 6.0))
        up = cv2.resize(crop, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
        up = self._clahe.apply(cv2.GaussianBlur(up, (3, 3), 0))
        corners, ids, _ = self._detect(up)
        if ids is None:
            return []
        return [(int(i), c.reshape(4, 2).astype(np.float64) / scale + [x0, y0]) for c, i in zip(corners, ids.ravel())]

    def _approximate(self, u: float, v: float, side: float) -> MarkerObservation:
        k = self.camera_matrix
        ray = np.array([(u - k[0, 2]) / k[0, 0], (v - k[1, 2]) / k[1, 1], 1.0])
        z = k[0, 0] * self.marker_length_m / max(side, 1.0)
        tvec = ray * z
        h = side / 2
        pts = np.array([[u - h, v - h], [u + h, v - h], [u + h, v + h], [u - h, v + h]])
        # facing the camera (marker z toward the camera): rotation of pi about x
        return MarkerObservation(-1, pts, np.array([np.pi, 0.0, 0.0]), tvec, float("nan"))

    def detect(self, image: np.ndarray) -> List[MarkerObservation]:
        if self.net is None:
            return super().detect(image)
        gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        found = list(super().detect(gray))  # full-frame enhanced ArUco pass
        cands = self.candidates(gray)
        self.last_candidates = cands
        for score, u, v, side in cands:
            if any(np.linalg.norm(o.corners_px.mean(0) - [u, v]) < max(8.0, 0.6 * side) for o in found):
                continue
            decoded = False
            for mid, pts in self._decode_crop(gray, u, v, side):
                if np.linalg.norm(pts.mean(0) - [u, v]) > max(10.0, side):
                    continue
                decoded = True
                if self.target_id is not None and mid != self.target_id:
                    continue
                obs = self._observation(mid, pts)
                if obs is not None:
                    found.append(obs)
            if not decoded and self.target_id is None and score >= self.approx_threshold:
                found.append(self._approximate(u, v, side))
        return sorted(found, key=lambda o: o.distance_m)
