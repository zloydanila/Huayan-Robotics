"""Hand-eye calibration, step 2: the AX = XB solver (modules/hand_eye/solve.py), synthetic data.

A made-up camera mount X and board position; robot poses around the board; the board poses
the camera "would see" are computed exactly, optionally with noise -- solve() must give X back.
"""
import os
import sys
import tempfile
import unittest

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "modules", "hand_eye"))

import solve as S  # noqa: E402


def rot(ax_deg, ay_deg, az_deg):
    a, b, c = np.radians([ax_deg, ay_deg, az_deg])
    rx = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    ry = np.array([[np.cos(b), 0, np.sin(b)], [0, 1, 0], [-np.sin(b), 0, np.cos(b)]])
    rz = np.array([[np.cos(c), -np.sin(c), 0], [np.sin(c), np.cos(c), 0], [0, 0, 1]])
    return rz @ ry @ rx


def T(R, t):
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = t
    return M


# camera ~90 mm out from the flange, slightly off-axis and tilted -- like a bracket would hold it
X_TRUE = T(rot(3, -88, 2), [45.0, -12.0, 92.0])
BOARD_IN_BASE = T(rot(90, 0, 90), [600.0, 50.0, 400.0])


def make_data(n=15, rot_deg=25.0, noise_mm=0.0, noise_deg=0.0, seed=1, axes=(1, 1, 1)):
    """Flange poses that keep the camera looking at the board from ~280 mm, with random tilts."""
    rng = np.random.default_rng(seed)
    F, C = [], []
    cam_at_board = T(np.eye(3), [0, 0, 280.0])          # camera 280 mm in front of the board, facing it
    for _ in range(n):
        tilt = rot(*(rng.uniform(-rot_deg, rot_deg, 3) * np.array(axes)))
        shift = T(tilt, rng.uniform(-40, 40, 3) * [1, 1, 0.5])
        T_board_cam = S.inv(cam_at_board @ shift)        # camera pose in the board frame (inverse of board->cam)
        T_base_cam = BOARD_IN_BASE @ T_board_cam
        F.append(T_base_cam @ S.inv(X_TRUE))
        Cb = S.inv(T_base_cam) @ BOARD_IN_BASE           # board -> camera, what detect() returns
        if noise_mm or noise_deg:
            Cb = T(rot(*rng.normal(0, noise_deg, 3)) @ Cb[:3, :3], Cb[:3, 3] + rng.normal(0, noise_mm, 3))
        C.append(Cb)
    return F, C


class Solve(unittest.TestCase):
    def test_exact_data(self):
        F, C = make_data()
        X = S.solve(F, C)
        np.testing.assert_allclose(X, X_TRUE, atol=1e-6)
        res = S.residuals(X, F, C)
        self.assertLess(res["max_mm"], 1e-6)
        np.testing.assert_allclose(res["board_in_base"], BOARD_IN_BASE, atol=1e-6)

    def test_realistic_noise(self):
        # detect() on a good color shot: ~0.3 mm / ~0.1 deg; the arm itself is far better
        F, C = make_data(n=20, noise_mm=0.3, noise_deg=0.1)
        X = S.solve(F, C)
        self.assertLess(np.linalg.norm(X[:3, 3] - X_TRUE[:3, 3]), 1.5)
        self.assertLess(S.angle_deg(X[:3, :3], X_TRUE[:3, :3]), 0.3)
        res = S.residuals(X, F, C)
        self.assertLess(res["mean_mm"], 1.5)

    def test_bad_shot_stands_out(self):
        F, C = make_data(n=15, noise_mm=0.2, noise_deg=0.05)
        C[7] = T(C[7][:3, :3], C[7][:3, 3] + [8.0, 0, 0])   # one wrong board pose
        res = S.residuals(S.solve(F, C), F, C)
        self.assertEqual(int(np.argmax(res["per_pose_mm"])), 7)

    def test_no_rotation_is_refused(self):
        F, C = make_data(rot_deg=1.0)
        with self.assertRaises(ValueError):
            S.solve(F, C)

    def test_one_axis_only_is_refused(self):
        F, C = make_data(axes=(0, 0, 1))                 # rotations about the camera's Z only
        with self.assertRaises(ValueError):
            S.solve(F, C)

    def test_too_few_poses(self):
        F, C = make_data(n=2)
        with self.assertRaises(ValueError):
            S.solve(F, C)

    def test_inv(self):
        A = T(rot(10, 20, 30), [1, 2, 3])
        np.testing.assert_allclose(S.inv(A) @ A, np.eye(4), atol=1e-12)

    def test_save_and_load(self):
        F, C = make_data()
        X = S.solve(F, C)
        path = os.path.join(tempfile.mkdtemp(), "he.json")
        S.save(path, X, S.residuals(X, F, C), len(F))
        np.testing.assert_allclose(S.load(path), X)


if __name__ == "__main__":
    unittest.main()