"""Hand-eye calibration, step 1: the ChArUco board (modules/hand_eye/board.py) without a camera.

Synthetic images: the board is rendered as a pinhole camera with a known K would see it
at a known pose; detect() must give that pose back.
"""
import os
import sys
import unittest

import cv2
import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "modules", "hand_eye"))

import board  # noqa: E402
import calib_color  # noqa: E402

W, H = 1280, 800                                   # same size as the Ferret IR / depth image
K = np.array([[900.0, 0, W / 2], [0, 900.0, H / 2], [0, 0, 1]])
PX_PER_MM = 8.0                                    # resolution of the flat board picture we warp
BOARD_W_MM = board.SQUARES[0] * board.SQUARE_MM
BOARD_H_MM = board.SQUARES[1] * board.SQUARE_MM
N_CORNERS = (board.SQUARES[0] - 1) * (board.SQUARES[1] - 1)


def rot(ax_deg, ay_deg, az_deg=0.0):
    """Rotation about camera X, then Y, then Z (degrees)."""
    a, b, c = np.radians([ax_deg, ay_deg, az_deg])
    rx = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    ry = np.array([[np.cos(b), 0, np.sin(b)], [0, 1, 0], [-np.sin(b), 0, np.cos(b)]])
    rz = np.array([[np.cos(c), -np.sin(c), 0], [np.sin(c), np.cos(c), 0], [0, 0, 1]])
    return rz @ ry @ rx


def pose(R, centre_cam_mm):
    """4x4 board -> camera that puts the board's CENTRE at centre_cam_mm (keeps it in view)."""
    centre_board = np.array([BOARD_W_MM / 2, BOARD_H_MM / 2, 0.0])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(centre_cam_mm, float) - R @ centre_board
    return T


def render(T):
    """What the camera K sees when the board is at pose T (board -> camera, mm)."""
    margin = 40
    w = int(BOARD_W_MM * PX_PER_MM) + 2 * margin
    h = int(BOARD_H_MM * PX_PER_MM) + 2 * margin
    flat = board.make_board().generateImage((w, h), marginSize=margin)
    # flat picture px -> board mm (origin = board's top-left corner, x right, y down)
    A = np.array([[1 / PX_PER_MM, 0, -margin / PX_PER_MM],
                  [0, 1 / PX_PER_MM, -margin / PX_PER_MM],
                  [0, 0, 1]])
    # board plane (z = 0) -> image: K [r1 r2 t]
    Hb = K @ np.column_stack([T[:3, 0], T[:3, 1], T[:3, 3]])
    return cv2.warpPerspective(flat, Hb @ A, (W, H), flags=cv2.INTER_AREA, borderValue=160)


def angle_deg(Ra, Rb):
    """Angle of the rotation that takes Ra to Rb."""
    c = (np.trace(Ra.T @ Rb) - 1) / 2
    return float(np.degrees(np.arccos(np.clip(c, -1, 1))))


class Board(unittest.TestCase):
    def test_geometry(self):
        b = board.make_board()
        self.assertEqual(tuple(b.getChessboardSize()), board.SQUARES)
        cols, rows = board.SQUARES
        self.assertEqual(len(b.getIds()), cols * rows // 2)              # markers sit in the white squares only
        self.assertEqual(len(b.getChessboardCorners()), N_CORNERS)       # inner corners

    def test_png_size(self):
        import tempfile
        path = os.path.join(tempfile.mkdtemp(), "b.png")
        img = board.save_png(path, dpi=300, margin_mm=10)
        px = 300 / 25.4
        self.assertEqual(img.shape, (round(BOARD_H_MM * px) + 2 * round(10 * px),
                                     round(BOARD_W_MM * px) + 2 * round(10 * px)))   # (rows, cols) = (h, w)
        self.assertTrue(os.path.exists(path))

    def test_camera_matrix(self):
        class Intr:
            fx, fy, cx, cy = 956.29, 955.0, 635.47, 395.57
        Km = board.camera_matrix(Intr)
        np.testing.assert_allclose(Km, [[956.29, 0, 635.47], [0, 955.0, 395.57], [0, 0, 1]])


class Detect(unittest.TestCase):
    def check(self, T_true, mm=1.0, deg=0.5):
        r = board.detect(render(T_true), K)
        self.assertIsNotNone(r, "board not found")
        T, n, err = r
        self.assertGreaterEqual(n, N_CORNERS - 5)
        self.assertLess(err, 0.5)
        self.assertLess(np.linalg.norm(T[:3, 3] - T_true[:3, 3]), mm)
        self.assertLess(angle_deg(T[:3, :3], T_true[:3, :3]), deg)
        return T

    # Straight-on is the weakest view for solvePnP (distance and tilt trade off); the robot
    # collection uses tilted views anyway, so the tolerance here is a bit wider.
    def test_facing_the_camera(self):
        self.check(pose(np.eye(3), [0, 0, 280]), mm=2.0)

    def test_tilted(self):
        self.check(pose(rot(25, -15, 10), [20, -15, 300]))

    def test_tilted_other_way_and_closer(self):
        self.check(pose(rot(-20, 30, -5), [-15, 10, 250]))

    def test_axes_meaning(self):
        # board moved 50 mm to the camera's right -> X of the pose grows by 50; further away -> Z grows
        R = rot(15, -10)
        a = self.check(pose(R, [0, 0, 280]))
        b = self.check(pose(R, [50, 0, 330]))
        np.testing.assert_allclose(b[:3, 3] - a[:3, 3], [50, 0, 50], atol=1.0)

    def test_empty_image(self):
        self.assertIsNone(board.detect(np.full((H, W), 128, np.uint8), K))

    def test_part_of_the_board_is_enough(self):
        # left half hidden: about half the corners are left -- the pose is still good to ~1 mm
        T_true = pose(rot(15, -10), [0, 0, 280])
        img = render(T_true)
        img[:, : W // 2] = 160
        T, n, err = board.detect(img, K)
        self.assertTrue(6 <= n < N_CORNERS, n)
        self.assertLess(np.linalg.norm(T[:3, 3] - T_true[:3, 3]), 1.5)

    def test_too_few_corners(self):
        img = render(pose(np.eye(3), [0, 0, 280]))
        img[:, : W // 2] = 160                                  # same half of the corners
        self.assertIsNone(board.detect(img, K, min_corners=N_CORNERS))
class ColorIntrinsics(unittest.TestCase):
    """calib_color.calibrate() must find the K the synthetic camera was rendered with."""

    def test_recovers_K(self):
        rng = np.random.default_rng(0)
        views = []
        for _ in range(15):
            R = rot(*rng.uniform(-35, 35, 2), rng.uniform(-20, 20))
            c = [rng.uniform(-60, 60), rng.uniform(-40, 40), rng.uniform(220, 380)]
            pts = calib_color.find_points(render(pose(R, c)))
            if pts is not None:
                views.append(pts)
        self.assertGreaterEqual(len(views), 12)
        res = calib_color.calibrate(views, (W, H))
        self.assertLess(res["rms"], 0.5)
        np.testing.assert_allclose(res["K"], K, atol=3.0)              # fx, fy, cx, cy within 3 px
        self.assertLess(np.abs(res["dist"]).max(), 0.05)                # the render has no distortion

    def test_too_few_views(self):
        with self.assertRaises(ValueError):
            calib_color.calibrate([], (W, H))

    def test_save_and_load(self):
        import tempfile
        res = dict(K=K, dist=np.zeros(5), rms=0.2, per_view=[0.2], n_views=1, image_size=[W, H])
        path = os.path.join(tempfile.mkdtemp(), "ci.json")
        calib_color.save(res, path)
        K2, d2 = calib_color.load(path)
        np.testing.assert_allclose(K2, K)
        self.assertEqual(d2.shape, (5,))

if __name__ == "__main__":
    unittest.main()