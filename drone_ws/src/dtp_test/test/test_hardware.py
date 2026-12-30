"""Hardware-readiness files: PX4 parameter files and the camera calibration tool."""

import importlib.util
import os
import re

import numpy as np
import pytest

from dtp_test.run_scenario import INDOOR_PX4_PARAMS, PX4_PARAMS

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))
PX4_CFG = os.path.join(REPO, "drone_ws", "src", "dtp_bringup", "config", "px4")


def load_cfg(name):
    vals = {}
    with open(os.path.join(PX4_CFG, name)) as f:
        for line in f:
            m = re.match(r"\s*param set-default (\w+) (\S+)\s*$", line)
            if m:
                vals[m.group(1)] = float(m.group(2))
            else:
                assert line.strip() == "" or line.lstrip().startswith("#"), line
    return vals


@pytest.mark.parametrize("name", ["x500_dtp.txt", "x500_dtp_indoor.txt"])
def test_real_flight_params_keep_failsafes(name):
    p = load_cfg(name)
    # sim-only overrides that disable failsafes must never reach real hardware
    assert p.get("NAV_DLL_ACT", 2) != 0
    assert "NAV_RCL_ACT" not in p and "COM_RCL_EXCEPT" not in p
    assert p["UXRCE_DDS_CFG"] == 102 and p["SER_TEL2_BAUD"] == 921600


def test_outdoor_params_match_simulated_limits():
    assert load_cfg("x500_dtp.txt")["MPC_XY_VEL_MAX"] == PX4_PARAMS["MPC_XY_VEL_MAX"]


def test_indoor_ekf_params_match_simulated_indoor_runs():
    p = load_cfg("x500_dtp_indoor.txt")
    for k, v in INDOOR_PX4_PARAMS.items():
        assert p[k] == pytest.approx(v), k


def _calib_module():
    spec = importlib.util.spec_from_file_location("calibrate_camera",
                                                  os.path.join(REPO, "tools", "calibrate_camera.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _rot(rx, ry):
    import cv2

    R, _ = cv2.Rodrigues(np.array([rx, ry, 0.0]))
    return R


def test_calibration_recovers_known_intrinsics(tmp_path):
    import cv2

    cc = _calib_module()
    board = cc.make_board(7, 5, 0.04, 0.03, "DICT_4X4_50")
    pps = 120
    tex = cc.board_image(board, pps)
    K = np.array([[600.0, 0, 330.0], [0, 600.0, 235.0], [0, 0, 1]])
    s = 0.04 / pps
    imgs = []
    for rx, ry, z in [(0.0, 0.0, 0.55), (0.35, 0.0, 0.6), (-0.35, 0.1, 0.6), (0.0, 0.4, 0.6),
                      (0.0, -0.4, 0.6), (0.3, 0.3, 0.65), (-0.3, -0.3, 0.65), (0.2, -0.3, 0.5)]:
        R = _rot(rx, ry)
        t = np.array([-0.14, -0.10, z]) + R @ np.zeros(3)
        H = K @ np.column_stack([R[:, 0], R[:, 1], t]) @ np.diag([s, s, 1.0])
        img = cv2.warpPerspective(tex, H, (640, 480), borderValue=255)
        imgs.append(img)
    res = cc.calibrate(imgs, board)
    assert res["used"] >= 6
    assert res["rms_px"] < 1.0
    assert res["K"][0, 0] == pytest.approx(600, rel=0.03)
    assert res["K"][0, 2] == pytest.approx(330, abs=10)
    y = cc.camera_info_yaml(res)
    assert "image_width: 640" in y and "distortion_model: plumb_bob" in y
