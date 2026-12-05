"""Painting: the gun's body / the camera against the part and the table (collide.py) and the part check's
ICP (verify.match) -- without the robot."""
import unittest

import numpy as np

from rawshan.processes.paint import collide as CL
from rawshan.processes.paint import verify as V

TABLE = dict(n=[0.0, 0.0, 1.0], d=0.0, center=[550.0, 0.0, 0.0])
GUN = dict(gun_tcp=[0.0, 0.0, 200.0, 0.0, 0.0, 0.0])          # nozzle 20 cm out along the flange's z


def _box(n=40000, seed=0, size=(200.0, 150.0, 80.0), at=(550.0, 0.0)):
    rng = np.random.default_rng(seed)
    sx, sy, sz = size
    f = rng.integers(5, size=n)
    x, y, z = rng.uniform(-sx / 2, sx / 2, n), rng.uniform(-sy / 2, sy / 2, n), rng.uniform(0, sz, n)
    P = np.c_[x, y, z]
    P[f == 0, 2] = sz
    P[f == 1, 0], P[f == 2, 0] = sx / 2, -sx / 2
    P[f == 3, 1], P[f == 4, 1] = sy / 2, -sy / 2
    return P + [at[0], at[1], 0.0]


class Collide(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.part = _box()
        cls.chk = CL.Checker(CL.flange_segments(GUN, None), cls.part, TABLE)

    def test_gun_down_over_the_part_at_standoff_is_clear(self):
        # flange 200 + 180 mm over the top (z 80): nozzle 180 mm off
        r = self.chk.check_route([550.0, 0.0, 600.0, 180.0, 0.0, 0.0], [[600.0, 0.0, 460.0, 180.0, 0.0, 0.0]])
        self.assertTrue(r["ok"], r)
        self.assertGreater(r["min_part_mm"], CL.PART_GAP_MM)

    def test_gun_body_into_the_part_is_red(self):
        # the gun lying sideways (flange z along -x) at the part's height: its body runs through the box
        r = self.chk.check_route([800.0, 0.0, 300.0, 0.0, -90.0, 0.0], [[800.0, 0.0, 40.0, 0.0, -90.0, 0.0]])
        self.assertFalse(r["ok"])
        self.assertIn("близко", r["issues"][0][1])

    def test_a_move_through_the_part_is_red_even_if_both_ends_are_clear(self):
        a = [350.0, 0.0, 280.0, 180.0, 0.0, 0.0]                 # nozzle at the top's height, left of the box ...
        b = [750.0, 0.0, 280.0, 180.0, 0.0, 0.0]                 # ... and right of it: between, the body over the top
        self.assertTrue(self.chk.check_route(a, [a])["ok"])
        r = self.chk.check_route(a, [b])
        self.assertFalse(r["ok"])

    def test_the_table(self):
        r = self.chk.check_route([300.0, 300.0, 400.0, 180.0, 0.0, 0.0], [[300.0, 300.0, 210.0, 180.0, 0.0, 0.0]])
        self.assertFalse(r["ok"])                                  # nozzle 10 mm over the table
        self.assertIn("стол", r["issues"][0][1])

    def test_measured_gun_body_replaces_the_default(self):
        segs = CL.gun_segments(dict(GUN, gun_body=[dict(name="корпус", a=[0, 0, 0], b=[0, 0, 100], r=30)]))
        self.assertEqual([s["name"] for s in segs], ["корпус"])


class PartCheck(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = _box(60000)
        view = _box(30000, seed=1)
        cls.view = view[view[:, 0] > 520.0]                       # what one camera view sees of it

    def test_in_place(self):
        r = V.match(self.view, self.model, TABLE)
        self.assertEqual(V.verdict(r)[0], "ok", r)

    def test_moved_a_little_and_a_lot(self):
        for d in (8.0, 40.0):
            r = V.match(self.view + [d, d / 2, 0.0], self.model, TABLE)
            self.assertEqual(V.verdict(r)[0], "moved", (d, r))

    def test_nothing_seen_is_unsure(self):
        r = V.match(self.view[:100], self.model, TABLE)
        self.assertEqual(V.verdict(r)[0], "unsure", r)


class PlanSource(unittest.TestCase):
    def test_mesh_first_then_the_cloud(self):
        import os
        import tempfile
        import open3d as o3d
        from rawshan.processes.paint import spray_path as SP
        d = tempfile.mkdtemp(prefix="rawshan_src_")
        box = o3d.geometry.TriangleMesh.create_box(0.2, 0.15, 0.08)
        box.translate((0.45, -0.075, 0.0))
        o3d.io.write_point_cloud(os.path.join(d, "model.ply"), o3d.geometry.PointCloud(
            o3d.utility.Vector3dVector(_box(20000) / 1000.0)))
        pts, src = SP.scan_points(d)
        self.assertEqual(src, "cloud")
        o3d.io.write_triangle_mesh(os.path.join(d, "mesh.ply"), box)
        pts, src = SP.scan_points(d)
        self.assertEqual(src, "mesh")
        self.assertGreater(len(pts), 5000)
        plan = SP.plan_for_scan(d, SP.SpraySettings(balance_iters=0), table=TABLE)
        self.assertEqual(plan.source, "mesh")
        self.assertGreater(min(TBL_h(p) for p in plan.points), 12.0 - 1e-6)    # the table's rim is cut off


def TBL_h(p):
    return float(p[2])


if __name__ == "__main__":
    unittest.main()
