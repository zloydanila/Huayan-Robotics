"""Spray paths for painting (rawshan/processes/paint/spray_path.py), no robot: the film arithmetic, the gun's
pose on every waypoint, normals of a step, and the whole chain on the scan simulator -- the part scanned by
ObjectScanJob, the path planned over the scanned cloud, the film laid by the path checked on the TRUE part
and the nozzle's clearance from it (~1 min)."""
import math
import tempfile
import time
import unittest

import numpy as np

from rawshan.processes.paint import spray_path as SP


def _truth(world, n=30000, above_mm=1.0):
    """Points + outward normals on the part's outside (not on the table, not inside where blocks touch)."""
    import open3d as o3d
    ps, ns = [], []
    for m, part in world.meshes:
        if part:
            m.compute_triangle_normals()
            pc = m.sample_points_uniformly(n, use_triangle_normal=True)
            ps.append(np.asarray(pc.points))
            ns.append(np.asarray(pc.normals))
    P, N = np.vstack(ps), np.vstack(ns)
    sc = _scene(world)
    outside = sc.compute_occupancy(o3d.core.Tensor((P + 2.0 * N).astype(np.float32))).numpy() == 0
    k = (P[:, 2] > above_mm) & (N[:, 2] > -0.5) & outside
    return P[k], N[k]


def _scene(world):
    import open3d as o3d
    sc = o3d.t.geometry.RaycastingScene()
    for m, part in world.meshes:
        if part:
            sc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(m))
    return sc


def _path_points(plan, step=5.0):
    pts = []
    for a, b in zip(plan.waypoints, plan.waypoints[1:]):
        n = max(2, int(math.ceil(np.linalg.norm(b.pos - a.pos) / step)) + 1)
        pts += [a.pos + (b.pos - a.pos) * t for t in np.linspace(0, 1, n)]
    return np.array(pts, dtype=np.float32)


class Arithmetic(unittest.TestCase):
    def test_film_and_speed(self):
        s = SP.SpraySettings(fan_width_mm=200.0, overlap=0.5, flow_ml_min=120.0, transfer_eff=0.5, speed_mm_s=200.0)
        self.assertAlmostEqual(s.pitch_mm, 100.0)
        self.assertAlmostEqual(s.wet_film_um(), 1000.0 / (200.0 * 100.0) * 1000.0)       # 1 ml/s landed -> 50 um
        self.assertAlmostEqual(s.speed_for_film(s.wet_film_um()), 200.0)

    def test_stripes_reach_free_edges_and_continue_into_a_flat_neighbour(self):
        vs = SP.stripe_offsets(0.0, 250.0, 90.0)
        self.assertEqual(vs[0], 0.0)
        self.assertEqual(vs[-1], 250.0)
        self.assertLessEqual(np.diff(vs).max(), 90.0)
        vs = SP.stripe_offsets(0.0, 250.0, 90.0, inset0=0.5)
        self.assertEqual(vs[0], 45.0)
        self.assertEqual(len(SP.stripe_offsets(0.0, 10.0, 90.0)), 1)


class FlatPlate(unittest.TestCase):
    """A flat plate: the raster lays the film the arithmetic says, evenly, the gun square to it."""

    @classmethod
    def setUpClass(cls):
        rng = np.random.default_rng(0)
        cls.P = np.c_[rng.uniform(300, 800, 40000), rng.uniform(-200, 200, 40000), np.full(40000, 100.0)]
        cls.N = np.tile([0.0, 0.0, 1.0], (len(cls.P), 1))
        cls.s = SP.SpraySettings(balance_iters=0)
        cls.plan = SP.plan_spray(cls.P, cls.s)

    def test_one_patch_zigzag(self):
        st = self.plan.stats()
        self.assertEqual(st["patches"], 1)
        self.assertGreaterEqual(st["stripes"], 5)
        stripes = [w.stripe for w in self.plan.waypoints if w.stripe >= 0]
        self.assertEqual(stripes, sorted(stripes))                     # stripe after stripe, no going back

    def test_film_is_the_arithmetic_and_even(self):
        f = SP.simulate_film(self.plan, self.P, self.N)
        inner = (np.abs(self.P[:, 0] - 550) < 150) & (np.abs(self.P[:, 1]) < 100)
        r = f[inner] / self.s.wet_film_um()
        # one stripe more than the width needs (the outer ones run on the edges): spacing a bit under the pitch,
        # the speed raised for it
        self.assertAlmostEqual(float(r.mean()), 1.0, delta=0.05)
        self.assertLess(float(r.std()), 0.03)
        self.assertGreater(float((f / self.s.wet_film_um()).min()), 0.6)    # the plate's own edges and corners

    def test_gun_pose(self):
        s = self.s
        for w in self.plan.waypoints:
            if not w.spray:
                continue
            self.assertAlmostEqual(float(np.linalg.norm(w.aim - w.pos)), s.standoff_mm, delta=0.5)
            self.assertTrue(np.allclose(w.axis, [0, 0, -1], atol=0.02))
            T = w.T()
            self.assertTrue(np.allclose(T[:3, :3].T @ T[:3, :3], np.eye(3), atol=1e-9))
        d = np.diff([w.pos for w in self.plan.waypoints if w.stripe == 1], axis=0)
        stroke = d[np.linalg.norm(d, axis=1) > 1].mean(axis=0)
        fan = self.plan.waypoints[5].fan
        self.assertLess(abs(float(fan @ stroke)) / np.linalg.norm(stroke), 0.05)        # fan across the stroke

    def test_spray_starts_before_the_plate_and_ends_after_it(self):
        s = self.s
        for k in {w.stripe for w in self.plan.waypoints if w.stripe >= 0}:
            ws = [w for w in self.plan.waypoints if w.stripe == k]
            on = [a.aim for a, b in zip(ws, ws[1:]) if b.spray] + [b.aim for a, b in zip(ws, ws[1:]) if b.spray]
            span = np.ptp(np.array(on)[:, 0])
            self.assertGreater(span, 500.0 + 2 * (s.spray_past_edge_mm - s.point_step_mm) - 5.0)   # waypoint grid
            self.assertFalse(ws[0].spray)                            # the move into a stripe: gun closed

    def test_flange_poses(self):
        X = np.eye(4)
        X[2, 3] = 250.0                                            # a gun 25 cm out along the flange's z
        poses = self.plan.flange_poses(X)
        from rawshan.scan.object.geometry import camera_T
        w = self.plan.waypoints[3]
        self.assertTrue(np.allclose(camera_T(poses[3], X), w.T(), atol=1e-6))


class Normals(unittest.TestCase):
    def test_the_inner_wall_of_a_step_faces_out(self):
        from rawshan.scan.object.sim import SimWorld
        P, N = _truth(SimWorld.step_on_table(), 20000)
        s = SP.SpraySettings()
        Q, M, down = SP.prepare(P, s, table=dict(n=[0, 0, 1.0], d=0.0))
        inner = (np.abs(Q[:, 0] - 600.0) < 2.0) & (Q[:, 2] > 70.0) & (Q[:, 2] < 140.0)   # x = 600: faces -x
        self.assertGreater(inner.sum(), 50)
        self.assertGreater((M[inner, 0] < -0.8).mean(), 0.95)


class ScannedPart(unittest.TestCase):
    """Scan the part in the simulator (ObjectScanJob), plan over the scanned cloud, check on the true part."""
    WORLD = "box_on_table"

    @classmethod
    def setUpClass(cls):
        from rawshan.scan.object.job import ObjectScanJob
        from rawshan.scan.object.sim import SimWorld, SimIO
        cls.world = getattr(SimWorld, cls.WORLD)()
        io = SimIO(cls.world)
        job = ObjectScanJob(io, cls.world.table, io.T_flange_depth, tempfile.mkdtemp(prefix="rawshan_paint_"))
        t0 = time.monotonic()
        while not job.done and time.monotonic() - t0 < 600:
            job.tick()
            if job.phase in ("cloud", "think", "saving"):
                time.sleep(0.002)                  # let the job's worker threads run
        cls.s = SP.SpraySettings()
        cls.plan = SP.plan_spray(job.model.pts, cls.s, table=cls.world.table, grid=job.model.grid)
        # the bottom 20 mm of the walls: the scan does not get down there (camera >= table + 15 cm) nor does
        # the gun aim square at it (nozzle >= gun_min_height_mm over the table)
        cls.P, cls.N = _truth(cls.world, above_mm=20.0)
        # only what the scan saw: a wall the scan found no safe pose for is not in the cloud, nothing plans
        # paint there (the scan's coverage is test_object_scan's business)
        import open3d as o3d
        d = np.asarray(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(cls.P)).compute_point_cloud_distance(
            o3d.geometry.PointCloud(o3d.utility.Vector3dVector(job.model.pts))))
        cls.P, cls.N = cls.P[d < 5.0], cls.N[d < 5.0]
        cls.film = SP.simulate_film(cls.plan, cls.P, cls.N) / cls.s.wet_film_um()

    def test_film_on_the_real_part(self):
        r = self.film
        self.assertGreater(((r > 0.7) & (r < 1.4)).mean(), 0.93, np.percentile(r, [1, 5, 50, 95, 99]))
        self.assertGreater(float(np.percentile(r, 5)), 0.7)
        self.assertAlmostEqual(float(np.median(r)), 1.0, delta=0.12)

    def test_nozzle_keeps_off_the_real_part_and_the_table(self):
        import open3d as o3d
        path = _path_points(self.plan)
        d = _scene(self.world).compute_distance(o3d.core.Tensor(path)).numpy()
        self.assertGreater(float(d.min()), 0.5 * self.s.standoff_mm)
        self.assertGreaterEqual(float(path[:, 2].min()), self.s.gun_min_height_mm - 1.0)

    def test_gun_square_to_the_surface(self):
        inc = [w.incidence_deg for w in self.plan.waypoints if w.spray]
        self.assertLess(np.percentile(inc, 95), self.s.max_incidence_deg)
        self.assertEqual(self.plan.warnings["over_incidence"], 0)

    def test_speeds_and_paint(self):
        st = self.plan.stats()
        sp = [w.speed for w in self.plan.waypoints]
        self.assertGreaterEqual(min(sp), self.s.min_speed_mm_s)
        self.assertLessEqual(max(sp), self.s.max_speed_mm_s * 2)
        self.assertGreater(st["paint_ml"], 0)
        self.assertLess(st["time_s"], 300)


class ScannedCurvedPart(ScannedPart):
    """A dome like a small hood: the gun follows the curve (axis tilts with the normal)."""
    WORLD = "hood_on_table"

    def test_the_gun_tilts_with_the_dome(self):
        tops = [w for w in self.plan.waypoints if w.spray and w.aim[2] > 70]
        tilt = [math.degrees(math.acos(float(-w.axis[2]))) for w in tops]
        self.assertGreater(max(tilt), 20.0)


if __name__ == "__main__":
    unittest.main()
