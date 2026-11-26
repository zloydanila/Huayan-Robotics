"""The robot was moved: finding a patch of the wall on an earlier scan's map (relocalize.py, to_base.py), no robot."""
import os
import sys
import tempfile
import unittest

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for p in ("modules/wall_scan_test", "modules/hand_eye", "modules/ferret/tests/single_shot"):
    sys.path.insert(0, os.path.join(REPO, p))

import relocalize as RL  # noqa: E402
import to_base as TB  # noqa: E402
from collect import pose_to_T  # noqa: E402


def relief(x, y):
    r = np.zeros_like(x)
    for cx, cy, a, w in RELIEF:
        r += a * np.exp(-((x - cx) ** 2 + (y - cy) ** 2) / w ** 2)
    return r


_rng = np.random.default_rng(7)
RELIEF = [(_rng.uniform(-0.2, 0.2), _rng.uniform(-0.12, 0.12), _rng.uniform(-0.0015, 0.0015), _rng.uniform(0.008, 0.03))
          for _ in range(160)]


def cloud(x0, x1, y0, y1, T=None, step=0.0012):
    import open3d as o3d
    xs, ys = np.meshgrid(np.arange(x0, x1, step), np.arange(y0, y1, step))
    x, y = xs.ravel(), ys.ravel()
    z = 0.27 - relief(x, y)
    P = np.c_[x, y, z]
    g = 0.5 + 40 * relief(x, y)
    pc = o3d.geometry.PointCloud()
    if T is not None:                         # express the points in another frame: P' = T^-1 P
        Ti = np.linalg.inv(T)
        P = P @ Ti[:3, :3].T + Ti[:3, 3]
    pc.points = o3d.utility.Vector3dVector(P)
    pc.colors = o3d.utility.Vector3dVector(np.c_[g, g, g].clip(0, 1))
    return pc


class Poses(unittest.TestCase):
    def test_rpy_round_trip_and_carrying_a_pose(self):
        for p in ([1, 2, 3, -89.3, 0.3, -171.6], [0, 0, 0, 10, 20, 30], [5, 5, 5, -120, 40, 170]):
            np.testing.assert_allclose(pose_to_T(TB.move_pose(np.eye(4), p)), pose_to_T(p), atol=1e-9)
        M = pose_to_T([800.0, 150.0, 0.0, 0.0, 0.0, 4.0])
        p = [100.0, -450.0, 900.0, -90.0, 0.0, -171.0]
        np.testing.assert_allclose(pose_to_T(TB.move_pose(M, p)), M @ pose_to_T(p), atol=1e-9)

    def test_not_relocalized_means_not_moved(self):
        with tempfile.TemporaryDirectory() as d:
            np.testing.assert_allclose(TB.base_moved(d), np.eye(4))
            self.assertIsNone(TB.relocalized(d))


class Locate(unittest.TestCase):
    def test_finds_a_shifted_turned_patch_on_the_map_without_a_hint(self):
        A = cloud(-0.2, 0.2, -0.12, 0.12)                       # the map (its own frame = identity)
        # the patch: 20 x 12 cm (a real frame is ~34 x 22) somewhere on the map, seen from a frame shifted 9 cm / 4 cm and turned 2 deg
        c, s_ = np.cos(np.radians(2.0)), np.sin(np.radians(2.0))
        T = np.eye(4)
        T[:3, :3] = [[c, -s_, 0], [s_, c, 0], [0, 0, 1]]
        T[:3, 3] = [0.09, -0.04, 0.0]
        B = cloud(-0.05, 0.15, -0.10, 0.02, T=T)                # B's points in its own frame
        found, info = RL.locate(A, B, np.eye(4), search_mm=250.0, rot_deg=4.0)
        self.assertTrue(info["ok"], info)
        truth = RL.m_to_mm(T)
        Pb = np.asarray(B.points)[::200] * 1000.0
        err = np.linalg.norm((Pb @ found[:3, :3].T + found[:3, 3]) - (Pb @ truth[:3, :3].T + truth[:3, 3]), axis=1)
        self.assertLess(err.mean(), 1.5, (err.mean(), info))


if __name__ == "__main__":
    unittest.main()
