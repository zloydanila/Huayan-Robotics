"""Color <-> depth calibration and map -> robot base (modules/hand_eye/color_depth.py, to_base.py),
synthetic, no robot / camera (~3 s)."""
import os
import sys
import unittest

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "modules", "hand_eye"))
sys.path.insert(0, os.path.join(REPO, "modules", "wall_scan_test"))
sys.path.insert(0, os.path.join(REPO, "modules", "ferret", "tests", "single_shot"))

import color_depth as CD  # noqa: E402
import to_base as TB  # noqa: E402
from collect import rpy_to_R  # noqa: E402

INTR = dict(fx=956.3, fy=956.3, cx=635.5, cy=395.6, width=1280, height=800)
BOARD_W, BOARD_H = CD.board_outline_mm()[2, :2]


def T_of(rpy, t):
    T = np.eye(4)
    T[:3, :3] = rpy_to_R(*rpy)
    T[:3, 3] = t
    return T


def render_depth(T_depth_board, thickness_mm=4.0, noise=0.3, rng=None):
    """Depth image of a board (rectangle in its z=0 plane) glued on a wall `thickness_mm` behind it."""
    v, u = np.mgrid[0:INTR["height"], 0:INTR["width"]].astype(np.float64)
    rays = np.stack([(u - INTR["cx"]) / INTR["fx"], (v - INTR["cy"]) / INTR["fy"], np.ones_like(u)], -1)
    R, t = T_depth_board[:3, :3], T_depth_board[:3, 3]
    n = R[:, 2]                                   # board normal (board z), in depth frame
    def hit(offset):
        p0 = t + n * offset
        s = (p0 @ n) / (rays @ n)
        return rays * s[..., None]
    P = hit(0.0)
    local = (P - t) @ R                           # board coordinates
    inside = (local[..., 0] > 0) & (local[..., 0] < BOARD_W) & (local[..., 1] > 0) & (local[..., 1] < BOARD_H)
    W = hit(thickness_mm if n @ t > 0 else -thickness_mm)   # the wall: thickness_mm farther from the camera
    z = np.where(inside, P[..., 2], W[..., 2])
    rng = rng or np.random.default_rng(0)
    return (z + rng.normal(0, noise, z.shape)).astype(np.float32)


class ColorDepth(unittest.TestCase):
    def test_recovers_the_transform_from_board_poses(self):
        T_dc = T_of((0.8, -1.2, 0.5), (24.0, -3.0, 1.5))            # depth <- color, the unknown
        rng = np.random.default_rng(3)
        poses, depths = [], []
        for rx, ry in [(-25, 0), (25, 0), (0, -25), (0, 25), (-18, 18), (18, -18), (15, 15), (-15, -15)]:
            T_cb = T_of((180 + rx, ry, rng.uniform(-20, 20)), (-BOARD_W / 2 + rng.uniform(-20, 20),
                                                                -BOARD_H / 2 + rng.uniform(-20, 20), 300.0))
            # board centre on the optical axis-ish: shift the board origin so its middle is in view
            c = T_cb[:3, :3] @ np.array([BOARD_W / 2, BOARD_H / 2, 0])
            T_cb[:3, 3] = np.array([rng.uniform(-15, 15), rng.uniform(-15, 15), 300.0]) - c
            poses.append(T_cb)
            depths.append(render_depth(T_dc @ T_cb, rng=rng))
        T, res = CD.solve_from_images(poses, depths, INTR)
        dR = np.degrees(np.arccos(np.clip((np.trace(T[:3, :3].T @ T_dc[:3, :3]) - 1) / 2, -1, 1)))
        dt = np.linalg.norm(T[:3, 3] - T_dc[:3, 3])
        self.assertLess(dR, 0.2, res)
        self.assertLess(dt, 1.0, (T[:3, 3], res))           # 4 mm board on the wall: only the board was used
        self.assertEqual(res["n_used"], 8)

    def test_refuses_tilts_in_one_direction_only(self):
        n = [np.array([np.sin(a), 0, -np.cos(a)]) for a in np.radians([-20, -5, 10, 25])]
        pairs = [(m, -300.0, m, -298.0) for m in n]
        with self.assertRaises(ValueError):
            CD.solve_planes(pairs)


class MapToBase(unittest.TestCase):
    def test_a_map_cell_goes_back_to_its_cloud_point(self):
        import open3d as o3d
        import wall_heightmap as WH
        rng = np.random.default_rng(5)
        x, y = rng.uniform(-0.15, 0.15, 80000), rng.uniform(-0.1, 0.1, 80000)
        z = 0.27 - 0.07 * x + 0.004 * np.exp(-((x - 0.05) ** 2 + y ** 2) / 0.0005)   # tilted wall + a 4 mm dip (farther)
        pc = o3d.geometry.PointCloud()
        pc.points = o3d.utility.Vector3dVector(np.c_[x, y, z])
        hm = WH.compute_wall_heightmap(pc)
        fr = hm["frame"]
        frame = (fr["origin_m"] * 1000, fr["u"], fr["v"], fr["n"])
        h = hm["heightmap_mm"]
        u0, u1, v0, v1 = hm["extent_mm"]
        i, j = np.unravel_index(np.nanargmin(h), h.shape)              # the dip's bottom
        uc, vc = u0 + (j + 0.5) * 2.0, v0 + (i + 0.5) * 2.0
        P = TB.map_to_base(np.eye(4), frame, uc, vc, h[i, j])          # identity: back into the cloud (mm)
        self.assertLess(np.linalg.norm(P[:2] - [50.0, 0.0]), 3.0, P)  # the dip is at x = 50, y = 0 mm
        self.assertAlmostEqual(P[2], (0.27 - 0.07 * 0.05 + 0.004) * 1000, delta=1.0)

    def test_chain_flange_camera_depth(self):
        T_flange_color = T_of((0, 0, 90), (0, 60, 80))
        T_color_depth = T_of((0, 0, 0), (-25, 0, 0))
        pose = [400.0, -450.0, 900.0, -90.0, 0.0, -170.0]
        T = TB.pose_to_T(pose) @ T_flange_color @ T_color_depth
        frame = (np.array([0, 0, 270.0]), np.array([1.0, 0, 0]), np.array([0, -1.0, 0]), np.array([0, 0, -1.0]))
        P = TB.map_to_base(T, frame, 0.0, 0.0, 0.0)
        expect = T @ np.array([0, 0, 270.0, 1])
        np.testing.assert_allclose(P, expect[:3], atol=1e-9)
        np.testing.assert_allclose(TB.normal_in_base(T, frame), T[:3, :3] @ [0, 0, -1.0], atol=1e-12)


if __name__ == "__main__":
    unittest.main()
