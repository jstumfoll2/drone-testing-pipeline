#!/usr/bin/env python3
"""Calibrate the down camera from photos of a ChArUco board.

Writes a ROS camera_info YAML (the format camera drivers and
camera_calibration use), so the real camera's intrinsics replace the
simulated ones the detector gets from /dtp/cam_down/camera_info.

  # print the board (A3 or larger, flat on a rigid sheet)
  python3 tools/calibrate_camera.py board --out board.png
  # 20-40 photos at different angles and distances, then
  python3 tools/calibrate_camera.py calibrate photos/*.png --out cam_down.yaml

Board defaults: 7 x 5 squares, 40 mm squares, 30 mm markers, DICT_4X4_50.
Measure the printed square and pass --square-mm / --marker-mm if they differ.
A reprojection error under 0.5 px is good; over 1 px means blurry or too few
photos. Works with OpenCV 4.6 (Ubuntu 24.04) and 4.7+.
"""

import argparse
import sys
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

aruco = cv2.aruco
NEW_API = hasattr(aruco, "CharucoDetector")  # OpenCV >= 4.7


def make_board(cols: int, rows: int, square_m: float, marker_m: float, dictionary: str):
    d = aruco.getPredefinedDictionary(getattr(aruco, dictionary))
    if NEW_API:
        return aruco.CharucoBoard((cols, rows), square_m, marker_m, d)
    return aruco.CharucoBoard_create(cols, rows, square_m, marker_m, d)


def board_image(board, px_per_square: int = 200) -> np.ndarray:
    cols, rows = (board.getChessboardSize() if NEW_API else board.getChessboardSize())
    size = (cols * px_per_square, rows * px_per_square)
    return board.generateImage(size) if NEW_API else board.draw(size)


def find_corners(gray: np.ndarray, board) -> Tuple[Optional[np.ndarray], Optional[np.ndarray]]:
    """ChArUco corner pixels and ids in one image (None when too few are seen)."""
    if NEW_API:
        cc, ci, _, _ = aruco.CharucoDetector(board).detectBoard(gray)
    else:
        corners, ids, _ = aruco.detectMarkers(gray, board.dictionary)
        if ids is None or len(ids) == 0:
            return None, None
        _, cc, ci = aruco.interpolateCornersCharuco(corners, ids, gray, board)
    if ci is None or len(ci) < 6:
        return None, None
    return cc, ci


def calibrate(images: Sequence[np.ndarray], board) -> dict:
    all_c: List[np.ndarray] = []
    all_i: List[np.ndarray] = []
    size = None
    for img in images:
        gray = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        size = gray.shape[::-1]
        cc, ci = find_corners(gray, board)
        if cc is not None:
            all_c.append(cc)
            all_i.append(ci)
    if len(all_c) < 4:
        raise RuntimeError(f"board found in only {len(all_c)} images; need at least 4 (20+ is better)")
    if NEW_API:
        obj, img = [], []
        for cc, ci in zip(all_c, all_i):
            o, p = board.matchImagePoints(cc, ci)
            obj.append(o)
            img.append(p)
        rms, K, dist, _, _ = cv2.calibrateCamera(obj, img, size, None, None)
    else:
        rms, K, dist, _, _ = aruco.calibrateCameraCharuco(all_c, all_i, board, size, None, None)
    return {"rms_px": float(rms), "K": K, "dist": dist.reshape(-1)[:5], "size": size, "used": len(all_c),
            "total": len(images)}


def camera_info_yaml(res: dict, name: str = "cam_down") -> str:
    w, h = res["size"]
    K = res["K"]
    P = np.hstack([K, np.zeros((3, 1))])

    def mat(rows, cols, data):
        vals = ", ".join(f"{float(v):.6f}" for v in np.asarray(data).reshape(-1))
        return f"  rows: {rows}\n  cols: {cols}\n  data: [{vals}]\n"

    return (f"# reprojection error {res['rms_px']:.3f} px from {res['used']} of {res['total']} images\n"
            f"image_width: {w}\nimage_height: {h}\ncamera_name: {name}\n"
            f"camera_matrix:\n{mat(3, 3, K)}distortion_model: plumb_bob\n"
            f"distortion_coefficients:\n{mat(1, 5, res['dist'])}"
            f"rectification_matrix:\n{mat(3, 3, np.eye(3))}projection_matrix:\n{mat(3, 4, P)}")


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("--cols", type=int, default=7)
    ap.add_argument("--rows", type=int, default=5)
    ap.add_argument("--square-mm", type=float, default=40.0)
    ap.add_argument("--marker-mm", type=float, default=30.0)
    ap.add_argument("--dictionary", default="DICT_4X4_50")
    sub = ap.add_subparsers(dest="cmd", required=True)
    b = sub.add_parser("board", help="write a printable board image")
    b.add_argument("--out", default="charuco_board.png")
    c = sub.add_parser("calibrate", help="calibrate from photos")
    c.add_argument("images", nargs="+")
    c.add_argument("--out", default="cam_down.yaml")
    c.add_argument("--name", default="cam_down")
    a = ap.parse_args(argv)
    board = make_board(a.cols, a.rows, a.square_mm / 1000, a.marker_mm / 1000, a.dictionary)
    if a.cmd == "board":
        cv2.imwrite(a.out, board_image(board))
        print(f"wrote {a.out}: print it unscaled and measure one square ({a.square_mm} mm expected)")
        return 0
    imgs = [cv2.imread(p, cv2.IMREAD_GRAYSCALE) for p in a.images]
    imgs = [i for i in imgs if i is not None]
    res = calibrate(imgs, board)
    with open(a.out, "w") as f:
        f.write(camera_info_yaml(res, a.name))
    print(f"wrote {a.out}: {res['rms_px']:.3f} px from {res['used']}/{res['total']} images, "
          f"fx={res['K'][0, 0]:.1f} fy={res['K'][1, 1]:.1f} cx={res['K'][0, 2]:.1f} cy={res['K'][1, 2]:.1f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
