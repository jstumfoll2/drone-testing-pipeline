"""Tests for the V2/V3 learned marker detector (CNN candidates + crop decode).

Uses the down camera of the generated vehicle (640x480, hfov 1.74). Tests that
need the trained network skip if models/marker_net.onnx is absent.
"""

import os

import cv2
import numpy as np
import pytest

from dtp_perception.aruco_core import camera_matrix_from_fov, dictionary_from_name
from dtp_perception.learned_detector import LearnedMarkerDetector, default_model_path, heat_peaks

W, H, HFOV = 640, 480, 1.74
K = camera_matrix_from_fov(W, H, HFOV)
HAS_MODEL = os.path.exists(default_model_path())


def scene(markers, noise=0.0, gain=1.0, seed=0):
    """Grey ground with markers viewed straight down: markers = [(id, u, v, side_px)]."""
    rng = np.random.default_rng(seed)
    img = np.full((H, W), 165, np.float32)
    d = dictionary_from_name("DICT_4X4_50")
    for mid, u, v, side in markers:
        n = 6 * 20
        tag = (cv2.aruco.generateImageMarker(d, mid, n) if hasattr(cv2.aruco, "generateImageMarker")
               else cv2.aruco.drawMarker(d, mid, n))
        tag = cv2.copyMakeBorder(tag, 20, 20, 20, 20, cv2.BORDER_CONSTANT, value=255)
        s = side * tag.shape[0] / n
        src = np.float32([[0, 0], [tag.shape[1], 0], [tag.shape[1], tag.shape[0]], [0, tag.shape[0]]])
        dst = np.float32([[u - s / 2, v - s / 2], [u + s / 2, v - s / 2], [u + s / 2, v + s / 2], [u - s / 2, v + s / 2]])
        M = cv2.getPerspectiveTransform(src, dst)
        warped = cv2.warpPerspective(tag.astype(np.float32), M, (W, H), flags=cv2.INTER_AREA)
        mask = cv2.warpPerspective(np.ones_like(tag, np.float32), M, (W, H))
        img = img * (1 - mask) + warped * mask
    img = img * gain + rng.normal(0, noise * 255, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


def test_heat_peaks_finds_local_maxima_with_subcell_centre():
    heat = np.zeros((60, 80), np.float32)
    heat[10, 20] = 0.9
    heat[10, 21] = 0.9  # plateau of two cells -> centre between them
    heat[40, 60] = 0.5
    heat[41, 60] = 0.2
    size = np.full_like(heat, 2.0)
    peaks = heat_peaks(heat, size, 0.3)
    assert len(peaks) >= 2
    s, u, v, side = peaks[0]
    assert s == pytest.approx(0.9)
    assert 20 * 4 < u < 22 * 4 and v == pytest.approx(10.5 * 4, abs=0.5)
    assert side == pytest.approx(20.0)


def test_missing_model_falls_back_to_enhanced_aruco(tmp_path):
    det = LearnedMarkerDetector(K, np.zeros(5), 0.5, model_path=str(tmp_path / "none.onnx"))
    assert not det.has_model
    obs = det.detect(scene([(3, 320, 240, 60)]))
    assert [o.marker_id for o in obs] == [3]


def test_approximate_pose_uses_apparent_size():
    det = LearnedMarkerDetector(K, np.zeros(5), 1.0, model_path="/nonexistent.onnx")
    o = det._approximate(W / 2, H / 2, K[0, 0] / 8.0)  # 1 m marker at 8 m spans fx/8 px
    assert o.marker_id == -1
    assert o.tvec == pytest.approx([0.0, 0.0, 8.0], abs=1e-6)


@pytest.mark.skipif(not HAS_MODEL, reason="trained model not present")
def test_network_finds_markers_and_decodes_ids():
    det = LearnedMarkerDetector(K, np.zeros(5), 1.0)
    img = scene([(7, 160, 120, 40), (12, 470, 330, 26)], noise=0.02)
    cands = det.candidates(img)
    # the network was trained on Gazebo renders, so on this flat synthetic scene only the
    # larger marker is required from it; the ArUco pass in detect() must still decode both
    assert any(abs(cu - 160) < 10 and abs(cv - 120) < 10 for _, cu, cv, _ in cands), cands
    assert {o.marker_id for o in det.detect(img)} >= {7, 12}


@pytest.mark.skipif(not HAS_MODEL, reason="trained model not present")
def test_target_id_filters_decoys():
    det = LearnedMarkerDetector(K, np.zeros(5), 1.0, target_id=7)
    obs = det.detect(scene([(7, 200, 200, 40), (9, 420, 260, 40)], noise=0.02))
    assert [o.marker_id for o in obs] == [7]
    # undecodable (tiny) candidates never pass a target-id filter
    obs = det.detect(scene([(9, 300, 240, 9)]))
    assert obs == []


@pytest.mark.skipif(not HAS_MODEL, reason="trained model not present")
def test_blank_ground_gives_no_detections():
    det = LearnedMarkerDetector(K, np.zeros(5), 1.0)
    assert det.detect(scene([], noise=0.03)) == []
