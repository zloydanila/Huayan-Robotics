"""Pure calculations, no robot / camera / saved scans: plaster fill plan, joining two
patches of a synthetic wall, camera axes (Procrustes), serpentine neighbours (~30 s)."""
import os
import sys
import unittest

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "modules", "wall_scan_test"))
sys.path.insert(0, os.path.join(REPO, "modules", "ferret", "tests", "single_shot"))

import fill_plan as FP  # noqa: E402
import camera_axes as CA  # noqa: E402


class FillPlan(unittest.TestCase):
    def test_flat_wall_gets_min_layer_everywhere(self):
        h = np.zeros((150, 200))
        p = FP.compute_fill_plan(h, 2.0, min_layer_mm=5.0)
        self.assertAlmostEqual(p["t_min_mm"], 5.0, places=1)
        self.assertAlmostEqual(p["t_max_mm"], 5.0, places=1)
        # volume = layer x area, both from the same plan
        self.assertAlmostEqual(p["litres"], 5.0 * p["area_m2"], delta=0.01)

    def test_dip_gets_thicker_layer(self):
        h = np.zeros((150, 200))
        h[60:90, 80:120] = -4.0
        p = FP.compute_fill_plan(h, 2.0, min_layer_mm=5.0)
        self.assertAlmostEqual(p["t_max_mm"], 9.0, delta=0.2)
        self.assertEqual(p["not_wall_cm2"], 0.0)

    def test_far_off_plane_is_not_wall(self):
        h = np.zeros((150, 200))
        h[60:90, 80:120] = -4.0
        h[:, :12] = -80.0                               # an opening / what's behind the board edge
        p = FP.compute_fill_plan(h, 2.0, min_layer_mm=5.0)
        self.assertGreater(p["not_wall_cm2"], 0.0)
        self.assertAlmostEqual(p["t_max_mm"], 9.0, delta=0.3, msg="the edge must not count as a 35 mm layer")


class RealBulgeStaysWall(unittest.TestCase):
    def test_a_45mm_step_is_plastered_not_cut_out(self):
        # scan 2026-11-18 10:01: a bulge with a ~45 mm sharp edge must stay in the plan
        h = np.zeros((150, 200))
        h[:, 100:] = 45.0
        p = FP.compute_fill_plan(h, 2.0, min_layer_mm=5.0)
        self.assertEqual(p["not_wall_cm2"], 0.0)
        self.assertGreater(p["t_max_mm"], 45.0)


class Trajectory(unittest.TestCase):
    def setUp(self):
        import trajectory as TR
        self.TR = TR
        h = np.zeros((150, 200))
        h[40:110, 60:140] = -25.0                      # a 25 mm dip -> 30 mm layer there
        h[:, 95:97] = np.nan                           # a 4 mm hole in the data: crossed, not a break
        self.plan = FP.compute_fill_plan(h, 2.0, 5.0)
        self.extent = (0.0, 400.0, 0.0, 300.0)

    def test_volume_matches_the_plan(self):
        tr = self.TR.plan_trajectory(self.plan["thickness_mm"], self.extent, 2.0, 60.0, 10.0)
        self.assertAlmostEqual(tr["litres"], self.plan["litres"], delta=0.03 * self.plan["litres"])

    def test_thick_spots_get_more_passes_and_holes_are_bridged(self):
        tr = self.TR.plan_trajectory(self.plan["thickness_mm"], self.extent, 2.0, 60.0, 10.0)
        self.assertEqual(tr["n_passes"], 3)            # 30 mm in 10 mm passes
        first = tr["passes"][0]["strokes"]
        self.assertEqual(len(first), tr["strips"])     # one stroke per strip: the 4 mm hole didn't break it
        self.assertTrue(all(p[1] <= 10.0 for ps in tr["passes"] for s in ps["strokes"] for p in s["pts"]))


class ReportNumbers(unittest.TestCase):
    def test_map_title_and_tiles_use_the_same_numbers(self):
        from report import wall_stats
        rng = np.random.default_rng(2)
        h = rng.normal(0, 1.5, (150, 200))
        h[:, :12] = -80.0
        a = wall_stats(h)
        b = FP.compute_fill_plan(h, 2.0)
        self.assertEqual((a["std_mm"], a["p05_mm"], a["p95_mm"]), (b["h_std_mm"], b["h_p05_mm"], b["h_p95_mm"]))
        self.assertGreater(a["not_wall_cm2"], 0)


def _synthetic_wall():
    """Relief (mm) and grey texture as functions of wall coordinates (mm)."""
    rng = np.random.default_rng(7)
    bumps = [(rng.uniform(-100, 700), rng.uniform(-100, 400), rng.uniform(40, 120), rng.uniform(-3, 3)) for _ in range(40)]
    tex = [(rng.uniform(-100, 700), rng.uniform(-100, 400), rng.uniform(4, 12), rng.uniform(-0.4, 0.4)) for _ in range(900)]

    def relief(x, y):
        z = np.zeros_like(x)
        for cx, cy, s, a in bumps:
            z += a * np.exp(-((x - cx) ** 2 + (y - cy) ** 2) / (2 * s * s))
        return z

    def grey(x, y):
        g = np.full_like(x, 0.5)
        for cx, cy, s, a in tex:
            g += a * np.exp(-((x - cx) ** 2 + (y - cy) ** 2) / (2 * s * s))
        return np.clip(g, 0, 1)
    return relief, grey


def _patch(relief, grey, x0, x1, y0, y1, origin_mm):
    """Points of the wall rectangle in a camera frame whose origin is at origin_mm (x, y) 260 mm off the wall."""
    import open3d as o3d
    xs, ys = np.meshgrid(np.arange(x0, x1, 2.0), np.arange(y0, y1, 2.0))
    x, y = xs.ravel(), ys.ravel()
    z = 260.0 - relief(x, y)
    pts = np.c_[x - origin_mm[0], y - origin_mm[1], z] / 1000.0
    pc = o3d.geometry.PointCloud()
    pc.points = o3d.utility.Vector3dVector(pts)
    g = grey(x, y)
    pc.colors = o3d.utility.Vector3dVector(np.c_[g, g, g])
    return pc


class PatchJoin(unittest.TestCase):
    def test_finds_neighbour_from_a_wrong_start(self):
        import open3d as o3d
        from patch_merge import register_patches
        relief, grey = _synthetic_wall()
        A = _patch(relief, grey, 0, 320, 0, 220, (160, 110))
        B = _patch(relief, grey, 220, 540, 0, 220, (380, 110))      # 100 mm overlap, camera 220 mm to the right
        T_true = np.eye(4)
        T_true[:3, 3] = np.array([220.0, 0.0, 0.0]) / 1000.0
        R = o3d.geometry.get_rotation_matrix_from_axis_angle(np.array([0, 0, np.radians(1.2)]))
        init = np.eye(4)
        init[:3, :3] = R
        init[:3, 3] = T_true[:3, 3] + np.array([0.035, -0.02, 0.0])  # 4 cm and 1.2 deg off
        T, info = register_patches(A, B, init, search_mm=80.0)
        pb = np.asarray(B.points)
        err = (pb @ T[:3, :3].T + T[:3, 3]) - (pb @ T_true[:3, :3].T + T_true[:3, 3])
        inplane = np.linalg.norm(err[:, :2], axis=1) * 1000
        self.assertLess(float(np.median(inplane)), 2.5, info)   # bench on real scans: 1-2 mm at 100 mm overlap
        self.assertLess(float(np.median(np.abs(err[:, 2]))) * 1000, 0.3, info)


class CameraAxes(unittest.TestCase):
    def test_procrustes_recovers_rotation(self):
        import open3d as o3d
        R_true = o3d.geometry.get_rotation_matrix_from_axis_angle(np.array([0.02, -0.075, 0.01])) @ \
            CA.formula_rotation(0, 2, 1, 1)
        rng = np.random.default_rng(3)
        d = np.c_[rng.uniform(-300, 300, 20), rng.uniform(-10, 10, 20), rng.uniform(-150, 150, 20)]
        t = d @ R_true.T + rng.normal(0, 0.5, d.shape)
        R = CA.procrustes(d, t)
        ang = np.degrees(np.arccos(np.clip((np.trace(R_true.T @ R) - 1) / 2, -1, 1)))
        self.assertLess(ang, 0.2)

    def test_serpentine_neighbours_use_physical_columns(self):
        # 3 x 3 scan order: row 0 left->right, row 1 right->left, row 2 left->right
        metas = [dict(row=r, col=c) for r in range(3) for c in range(3)]
        pairs = set(CA._neighbour_pairs(metas))
        # scan index 0 = (row 0, phys col 0); index 5 = (row 1, scan col 2) = phys col 0 -> vertical neighbours
        self.assertIn((0, 5), pairs)
        self.assertNotIn((0, 3), pairs)                 # index 3 = row 1, phys col 2: not above index 0
        self.assertEqual(len(pairs), 12)


if __name__ == "__main__":
    unittest.main()
