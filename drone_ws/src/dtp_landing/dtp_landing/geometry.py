"""Frame conventions and conversions used by the landing system.

Frames:
  * world ENU: Gazebo world frame (x east, y north, z up). Ground truth and
    scenario files use it.
  * local NED: PX4 local frame (x north, y east, z down), origin at the take-off
    point. The landing system works in this frame because that is what PX4
    reports and accepts.
  * body FRD: PX4 body frame (x forward, y right, z down).
  * camera optical: x right, y down, z out of the lens (OpenCV convention).

The take-off point is the world origin in every scenario, so
``NED = (ENU_y, ENU_x, -ENU_z)`` holds exactly in simulation.
"""

from __future__ import annotations

from typing import Iterable

import numpy as np


def enu_to_ned(v: Iterable[float]) -> np.ndarray:
    x, y, z = (float(a) for a in v)
    return np.array([y, x, -z])


def ned_to_enu(v: Iterable[float]) -> np.ndarray:
    n, e, d = (float(a) for a in v)
    return np.array([e, n, -d])


def quat_wxyz_to_matrix(q: Iterable[float]) -> np.ndarray:
    """Rotation matrix for a unit quaternion given as (w, x, y, z) (PX4 order)."""
    w, x, y, z = (float(a) for a in q)
    n = np.sqrt(w * w + x * x + y * y + z * z)
    if n == 0.0:
        return np.eye(3)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def yaw_from_quat_wxyz(q: Iterable[float]) -> float:
    """Heading (rotation about NED z) of an FRD->NED attitude quaternion."""
    r = quat_wxyz_to_matrix(q)
    return float(np.arctan2(r[1, 0], r[0, 0]))


# Down-looking camera: PX4's x500_mono_cam_down mounts mono_cam pitched +90 deg,
# so the optical axis points along body +z (down), image right is body +y
# (right) and image down is body -x (backwards).
DOWN_CAM_OPTICAL_TO_FRD = np.array([
    [0.0, -1.0, 0.0],
    [1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0],
])

# Forward-looking depth camera: optical z along body x, image right along
# body y, image down along body z.
FWD_CAM_OPTICAL_TO_FRD = np.array([
    [0.0, 0.0, 1.0],
    [1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
])


def camera_points_to_ned(points_optical: np.ndarray, optical_to_frd: np.ndarray,
                         cam_offset_frd: Iterable[float], attitude_wxyz: Iterable[float],
                         position_ned: Iterable[float]) -> np.ndarray:
    """Transform (N, 3) points from a camera optical frame into local NED."""
    p = np.asarray(points_optical, dtype=float).reshape(-1, 3)
    r_body_to_ned = quat_wxyz_to_matrix(attitude_wxyz)
    body = p @ optical_to_frd.T + np.asarray(list(cam_offset_frd), dtype=float)
    return body @ r_body_to_ned.T + np.asarray(list(position_ned), dtype=float)
