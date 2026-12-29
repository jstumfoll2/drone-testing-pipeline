import math

import numpy as np

from dtp_landing.geometry import (DOWN_CAM_OPTICAL_TO_FRD, FWD_CAM_OPTICAL_TO_FRD, camera_points_to_ned,
                                  enu_to_ned, ned_to_enu, quat_wxyz_to_matrix, yaw_from_quat_wxyz)


def yaw_q(yaw):
    return [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]


def test_enu_ned_roundtrip():
    assert np.allclose(enu_to_ned([1, 2, 3]), [2, 1, -3])
    assert np.allclose(ned_to_enu(enu_to_ned([1, 2, 3])), [1, 2, 3])


def test_yaw():
    assert math.isclose(yaw_from_quat_wxyz(yaw_q(0.7)), 0.7, abs_tol=1e-9)
    assert np.allclose(quat_wxyz_to_matrix([1, 0, 0, 0]), np.eye(3))


def test_down_camera_level_hover():
    # Marker 2 m ahead (north) and 1 m right (east) of a vehicle hovering at 10 m, heading north.
    # Down camera: image right = body right, image down = body backwards.
    p_opt = np.array([[1.0, -2.0, 10.0]])
    ned = camera_points_to_ned(p_opt, DOWN_CAM_OPTICAL_TO_FRD, [0, 0, 0], yaw_q(0.0), [0, 0, -10])
    assert np.allclose(ned, [[2, 1, 0]])


def test_down_camera_with_yaw_and_offset():
    # Heading east: body forward = east. Marker straight below the camera.
    ned = camera_points_to_ned(np.array([[0.0, 0.0, 10.1]]), DOWN_CAM_OPTICAL_TO_FRD, [0, 0, -0.1],
                               yaw_q(math.pi / 2), [5, 5, -10])
    assert np.allclose(ned, [[5, 5, 0]])
    # 1 m image-up (body forward = east) -> +1 east
    ned = camera_points_to_ned(np.array([[0.0, -1.0, 10.0]]), DOWN_CAM_OPTICAL_TO_FRD, [0, 0, 0],
                               yaw_q(math.pi / 2), [5, 5, -10])
    assert np.allclose(ned, [[5, 6, 0]])


def test_forward_camera():
    # 10 m straight ahead along the optical axis while heading north.
    ned = camera_points_to_ned(np.array([[0.0, 0.0, 10.0]]), FWD_CAM_OPTICAL_TO_FRD, [0, 0, 0],
                               yaw_q(0.0), [0, 0, -10])
    assert np.allclose(ned, [[10, 0, -10]])
    ned = camera_points_to_ned(np.array([[1.0, 1.0, 10.0]]), FWD_CAM_OPTICAL_TO_FRD, [0, 0, 0],
                               yaw_q(0.0), [0, 0, -10])
    assert np.allclose(ned, [[10, 1, -9]])  # right -> east, image down -> lower
