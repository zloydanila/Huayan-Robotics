"""Scan of an object from all sides (rawshan/scan/object): the pieces, the whole exploration on a simulated
table + part (coverage, and clearance from the REAL part on every move), the search for a part that is not
in the first frame, and the station running it on fake hardware (~2 min)."""
import functools
import json
import os
import tempfile
import time
import unittest

import numpy as np

from rawshan.scan.object import geometry as G
from rawshan.scan.object import table as OT
from rawshan.scan.object.voxels import VoxelGrid, UNKNOWN, FREE, PART, EMPTY


class Geometry(unittest.TestCase):
    def test_flange_camera_round_trip(self):
        from rawshan.scan.object.sim import SIM_T_FLANGE_DEPTH as X
        T = G.look_at([500.0, 100.0, 400.0], [520.0, 0.0, 50.0])
        pose = G.flange_pose_for(T, X)
        self.assertTrue(np.allclose(G.camera_T(pose, X), T, atol=1e-6))

    def test_look_at_points_the_axis_and_keeps_the_hint(self):
        T = G.look_at([0, 0, 300.0], [0, 0, 0.0], x_hint=[0, 1, 0])
        self.assertTrue(np.allclose(T[:3, 2], [0, 0, -1]))
        self.assertTrue(np.allclose(T[:3, 0], [0, 1, 0]))

    def test_depth_to_points(self):
        intr = dict(width=4, height=2, fx=2.0, fy=2.0, cx=2.0, cy=1.0)
        d = np.zeros((2, 4)); d[1, 2] = 300.0
        self.assertTrue(np.allclose(G.depth_to_points(d, intr), [[0.0, 0.0, 300.0]]))


    def test_depth_rays_match_the_actual_sampled_pixels(self):
        intr = dict(width=7, height=5, fx=6.0, fy=6.0, cx=3.1, cy=2.2)
        d = np.arange(35).reshape(5, 7) + 200.25
        for nu, nv in ((7, 5), (3, 2)):
            u, v = G.sample_pixels(intr, nu, nv)
            rays = G.pixel_rays(intr, nu, nv)
            p = rays * (d[v, u].ravel() / rays[:, 2])[:, None]
            full = G.depth_to_points(d, intr).reshape(5, 7, 3)
            np.testing.assert_allclose(p, full[v, u].reshape(-1, 3))
        np.testing.assert_allclose(G.depth_to_points(d, intr, 2), full[::2, ::2].reshape(-1, 3))


class Registration(unittest.TestCase):
    def setUp(self):
        from rawshan.scan.object.model import ObjectModel
        x, y = np.mgrid[500:660:2, -80:80:2]
        self.plane = np.c_[x.ravel(), y.ravel(), np.full(x.size, 100.)]
        self.model = ObjectModel({})
        self.model.part_pts = lambda: self.plane

    def test_correct_real_normal_offset(self):
        src = self.plane + [0., 0., 2.]
        T, info = self.model._icp(src)
        self.assertTrue(info["used"], info)
        np.testing.assert_allclose(G.transform(T, src)[:, 2], 100., atol=0.01)

    def test_reject_slide_and_rotation_about_base(self):
        from unittest.mock import patch
        from types import SimpleNamespace
        import open3d as o3d
        for reason in ("weak_gain", "limits"):
            T = np.eye(4)
            if reason == "weak_gain":
                T[0, 3] = 6.
            else:
                T[:3, :3] = o3d.geometry.get_rotation_matrix_from_xyz((0, 0, np.deg2rad(1.0)))
            fake = SimpleNamespace(transformation=T, fitness=0.98)
            with patch.object(o3d.pipelines.registration, "registration_icp", return_value=fake):
                correction, info = self.model._icp(self.plane)
            self.assertEqual(info["reason"], reason)
            np.testing.assert_array_equal(correction, np.eye(4))


class Voxels(unittest.TestCase):
    def test_grow_keeps_what_is_known(self):
        g = VoxelGrid([0, 0, 0], [100, 100, 100], 10.0)
        g.mark_surface(np.array([[55.0, 55.0, 55.0]]), PART)
        g.grow_to([-200, 0, 0], [100, 300, 100])
        self.assertEqual(g.state_at(np.array([[55.0, 55.0, 55.0]]))[0], PART)
        self.assertEqual(g.state_at(np.array([[-150.0, 250.0, 50.0]]))[0], UNKNOWN)

    def test_free_up_to_the_surface_and_the_view_stops_at_it(self):
        g = VoxelGrid([-100, -100, -50], [100, 100, 400], 10.0)
        o = np.array([0.0, 0.0, 300.0])
        g.mark_free(o, np.array([[0.0, 0.0, 0.0]]))
        g.mark_surface(np.array([[0.0, 0.0, 0.0]]), PART)
        self.assertEqual(g.state_at(np.array([[0.0, 0.0, 150.0]]))[0], FREE)
        target = np.zeros_like(g.s, dtype=bool)
        i, j, k = g.index(np.array([[0.0, 0.0, -30.0]]))[0][0]          # behind the surface
        target[i, j, k] = True
        T = G.look_at(o, [0, 0, 0])
        self.assertEqual(len(g.visible(T, np.array([[0.0, 0.0, 1.0]]), 0.0, 400.0, target)), 0)
        target[:] = False
        i, j, k = g.index(np.array([[0.0, 0.0, 100.0]]))[0][0]          # in front of it: seen
        target[i, j, k] = True
        self.assertEqual(len(g.visible(T, np.array([[0.0, 0.0, 1.0]]), 0.0, 400.0, target)), 1)

    def test_frontier_is_next_to_the_part_and_to_looked_at_space(self):
        g = VoxelGrid([0, 0, 0], [100, 100, 100], 10.0)
        g.mark_surface(np.array([[45.0, 45.0, 45.0]]), PART)
        self.assertFalse(g.frontier().any())                    # nothing looked at yet
        g.mark_surface(np.array([[45.0, 45.0, 65.0]]), EMPTY)
        f = g.frontier()
        self.assertTrue(f[4, 4, 5])                             # between the part and the looked-at voxel
        self.assertFalse(f[4, 4, 2])                            # far from the part
        self.assertFalse(f[4, 4, 4])                            # the part itself


class Table(unittest.TestCase):
    def test_fit_and_refuse(self):
        rng = np.random.default_rng(0)
        xy = rng.uniform(-150, 150, (20000, 2))
        z = 0.02 * xy[:, 0] - 12.0 + rng.normal(0, 0.3, len(xy))
        t = OT.fit_table(np.c_[xy, z])
        self.assertGreater(t["n"][2], 0.99)
        self.assertAlmostEqual(OT.height(t, [0.0, 0.0, -12.0]), 0.0, delta=1.0)
        wall = np.c_[xy[:, 0], np.zeros(len(xy)), xy[:, 1]]       # a vertical plane: not a table
        with self.assertRaises(ValueError):
            OT.fit_table(wall)


def _run(job, timeout=600):
    t0 = time.monotonic()
    while not job.done and time.monotonic() - t0 < timeout:
        job.tick()
        if job.phase in ("cloud", "think", "saving"):
            time.sleep(0.002)
    return job


def _coverage(world, model_pts, tol=5.0):
    import open3d as o3d
    truth = world.part_surface_points(30000)
    d = np.asarray(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(truth)).compute_point_cloud_distance(
        o3d.geometry.PointCloud(o3d.utility.Vector3dVector(model_pts))))
    return truth, d < tol


def _clearance(world, io, start_pose):
    """Air between the REAL part / the table and anything on the flange (camera body, bracket, wrist: body.py
    spheres) over every move, the moves driven like a MoveL (flange straight, orientation the shortest turn)."""
    import open3d as o3d
    from rawshan.calib.collect import pose_to_T
    from rawshan.hw.camera.body import Body, default
    sc = o3d.t.geometry.RaycastingScene()
    for m, is_part in world.meshes:
        if is_part:
            sc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(m))
    body = Body(default(io.T_flange_depth))
    poses = [start_pose] + [p for route in io.routes for p, _, _ in route]
    pts, r = [], []
    for pa, pb in zip(poses[:-1], poses[1:]):
        Ta, Tb = pose_to_T(pa), pose_to_T(pb)
        for t in np.linspace(0, 1, 40):
            pts.append(body.in_base(G.interp_T(Ta, Tb, t)))
            r.append(body.r)
    P, R = np.vstack(pts).astype(np.float32), np.concatenate(r)
    d = sc.compute_distance(o3d.core.Tensor(P)).numpy() - R
    return float(d.min()), float((P[:, 2] - R).min())


class Exploration(unittest.TestCase):
    """The whole job on a simulated table + box (moves instant, IK = a reach envelope)."""

    @classmethod
    def setUpClass(cls):
        from rawshan.scan.object.job import ObjectScanJob
        from rawshan.scan.object.sim import SimWorld, SimIO
        cls.world = SimWorld.box_on_table()
        cls.io = SimIO(cls.world)
        cls.start = cls.io.pose()
        cls.folder = tempfile.mkdtemp(prefix="rawshan_obj_")
        cls.job = _run(ObjectScanJob(cls.io, cls.world.table, cls.io.T_flange_depth, cls.folder))

    def test_it_stops_by_itself(self):
        self.assertTrue(self.job.done)
        self.assertLess(self.job.shots, self.job.s.max_views)

    def test_top_and_every_side_are_covered(self):
        truth, ok = _coverage(self.world, self.job.model.pts)
        top = truth[:, 2] > truth[:, 2].max() - 1
        self.assertGreater(ok[top].mean(), 0.98)
        for name, sel in (("x-", np.abs(truth[:, 0] - 350) < 1), ("x+", np.abs(truth[:, 0] - 750) < 1),
                          ("y-", np.abs(truth[:, 1] + 125) < 1), ("y+", np.abs(truth[:, 1] - 125) < 1)):
            self.assertGreater(ok[sel & ~top].mean(), 0.85, name)

    def test_never_near_the_real_part_nor_the_table(self):
        d, z = _clearance(self.world, self.io, self.start)
        self.assertGreater(d, 50.0)           # air from the camera body / bracket / wrist to the part
        self.assertGreater(z, 95.0)           # ... and to the table (table_gap_mm = 100)

    def test_mesh_lies_on_the_part(self):
        """mesh.ply / mesh.bin (TSDF of the frames, cut to the part): on the real box, covering it."""
        import struct
        import open3d as o3d
        r = self.job.result
        self.assertIn("mesh", r, r.get("mesh_error"))
        with open(os.path.join(self.folder, "mesh.bin"), "rb") as f:
            buf = f.read()
        self.assertEqual(buf[:4], b"RSM1")
        nv, nt = struct.unpack("<II", buf[4:12])
        self.assertEqual(len(buf), 12 + nv * 12 + nt * 12)
        v = np.frombuffer(buf, "<f4", nv * 3, 12).reshape(-1, 3).astype(float)
        sc = o3d.t.geometry.RaycastingScene()
        for m, is_part in self.world.meshes:
            if is_part:
                sc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(m))
        d = sc.compute_distance(o3d.core.Tensor(v.astype(np.float32))).numpy()
        self.assertGreater((d < 5.0).mean(), 0.95, f"mesh off the part: p95 {np.percentile(d, 95):.1f} mm")   # 2 mm TSDF voxels; edges
        truth = self.world.part_surface_points(20000)
        dm = np.asarray(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(truth)).compute_point_cloud_distance(
            o3d.geometry.PointCloud(o3d.utility.Vector3dVector(v))))
        self.assertGreater((dm < 5.0).mean(), 0.85, "the mesh covers the part")
        self.assertTrue(os.path.isfile(os.path.join(self.folder, "mesh.ply")))

    def test_files(self):
        for f in ("model.ply", "preview.png", "result.json", "grid.npz", os.path.join("shot_01", "meta.json")):
            self.assertTrue(os.path.isfile(os.path.join(self.folder, f)), f)
        self.assertEqual(self.job.result["shots"], self.job.shots)
        with open(os.path.join(self.folder, "placements.json")) as f:
            placements = json.load(f)
        self.assertEqual(len(placements), self.job.shots)
        self.assertEqual(sum(self.job.result["icp_reasons"].values()), self.job.shots)
        np.testing.assert_allclose(placements["shot_01"]["T_base_depth"], self.job.model.placements[0])


class LowWalls(unittest.TestCase):
    """2026-12-05: walls 4-6 cm high next to the table (the edge of a hood) were barely scanned -- level and
    45 deg views of them bring the camera body within 10 cm of the table, the side facing the robot is out of
    reach, and the score's rays were too sparse to see a strip that thin. The painting planner skipped them."""

    def test_the_low_walls_of_a_hood_are_covered_and_the_moves_stay_clear(self):
        from rawshan.scan.object.job import ObjectScanJob
        from rawshan.scan.object.sim import SimWorld, SimIO
        world = SimWorld.hood_on_table()
        io = SimIO(world)
        start = io.pose()
        job = _run(ObjectScanJob(io, world.table, io.T_flange_depth, tempfile.mkdtemp(prefix="rawshan_obj_")))
        import open3d as o3d
        cloud = o3d.io.read_point_cloud(os.path.join(job.folder, "model.ply"))
        truth, ok = _coverage(world, np.asarray(cloud.points) * 1000)
        self.assertGreater(ok[truth[:, 0] < 320.01].mean(), 0.75, "x- wall without crown")
        for name, sel in (("x-", truth[:, 0] < 325), ("x+", truth[:, 0] > 775),
                          ("y-", truth[:, 1] < -155), ("y+", truth[:, 1] > 155)):
            self.assertGreater(ok[sel].mean(), 0.75, name)       # was 5-75 % (x- 5 %)
        self.assertIn("mesh", job.result, job.result.get("mesh_error"))
        mesh = o3d.io.read_triangle_mesh(os.path.join(job.folder, "mesh.ply"))
        mesh.scale(1000., [0., 0., 0.])
        scene = o3d.t.geometry.RaycastingScene()
        scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
        wall = truth[truth[:, 0] < 320.01]
        distance = scene.compute_distance(o3d.core.Tensor(wall.astype(np.float32))).numpy()
        self.assertGreater((distance < 5.).mean(), 0.75, "x- wall in the painting mesh")
        self.assertGreater(job.result["cloud_within_5mm_pct"], 95.)
        d, z = _clearance(world, io, start)
        self.assertGreater(d, 50.0)
        self.assertGreater(z, 95.0)


class Unreachable(unittest.TestCase):
    def test_a_view_the_arm_cannot_reach_is_retried_turned_about_the_axis(self):
        """2026-12-02 on the robot: views refused by the IK were remembered whatever the turn about the camera
        axis -- the other turns (other wrist angles) were never tried, the scan ended "no safe poses"."""
        from rawshan.scan.object.planner import Planner, Settings
        pl = Planner.__new__(Planner)
        pl.s, pl.blocked = Settings(), []
        T = G.look_at(np.array([500.0, 0.0, 300.0]), np.array([500.0, 100.0, 0.0]))
        pl.blocked.append(T)
        self.assertTrue(pl._blocked(T))
        z = T[:3, 2]
        T2 = G.look_at(T[:3, 3], T[:3, 3] + z, -T[:3, 0])          # the same view, camera turned half round
        self.assertFalse(pl._blocked(T2))


class Phantoms(unittest.TestCase):
    """2026-12-02, the first real scans: above a part the table is out of the Ferret's range and the camera
    invents surfaces there -- blobs 10-15 cm from the camera that move from frame to frame. They became
    "part" and the robot spent 60 views chasing them."""

    def test_blobs_seen_once_are_not_the_part(self):
        from rawshan.scan.object.job import ObjectScanJob
        from rawshan.scan.object.planner import Settings
        from rawshan.scan.object.sim import SimWorld, SimIO

        class PhantomIO(SimIO):
            rng = np.random.default_rng(3)

            def capture(self):
                cap = super().capture()
                d = cap["depth_mm"]
                for _ in range(3):                     # solid blobs where nothing is in range
                    v, u = int(self.rng.integers(0, d.shape[0] - 30)), int(self.rng.integers(0, d.shape[1] - 40))
                    win = d[v:v + 30, u:u + 40]
                    win[win == 0] = float(self.rng.uniform(200.0, 240.0))
                return cap

        world = SimWorld.box_on_table(size=(300.0, 200.0, 100.0))
        io = PhantomIO(world, start_cam_pos=(550.0, 40.0, 380.0), look_at_pt=(550.0, 0.0, 100.0))
        job = _run(ObjectScanJob(io, world.table, io.T_flange_depth, tempfile.mkdtemp(prefix="rawshan_obj_"),
                                 Settings(max_views=25)))
        p = job.model.part_pts()
        self.assertGreater(len(p), 5000)
        lo, hi = np.array([400.0, -100.0, 0.0]), np.array([700.0, 100.0, 100.0])
        dist = np.maximum(np.maximum(lo - p, p - hi), 0.0).max(axis=1)
        # a blob right at the part (within the 4 voxels the part grows through what one frame saw) stays until
        # it is looked at again; nothing farther
        self.assertLess((dist > 25.0).mean(), 0.02, f"{(dist > 25.0).sum()} of {len(p)} part points are phantoms")
        self.assertEqual(int((dist > 60.0).sum()), 0)
        self.assertGreater(job.model.others, 0, "the phantoms were seen (and kept apart)")

    def test_the_frame_filter_drops_holey_blobs(self):
        from rawshan.scan.object.cloud import object_cloud_job
        from rawshan.scan.object.sim import SIM_INTR
        d = np.zeros((200, 320), np.float32)
        d[20:120, 20:150] = 250.0                          # a solid surface
        rng = np.random.default_rng(1)
        blob = rng.random((60, 80)) < 0.35                  # a holey phantom
        d[100:160, 200:280][blob] = 220.0
        d[150:160, 20:40] = 330.0                           # beyond the believed range
        pts, _ = object_cloud_job(d, None, None, dict(SIM_INTR), max_range_mm=310.0)
        z = pts[:, 2] * 1000.0
        self.assertGreater(int((np.abs(z - 250.0) < 1).sum()), 0.8 * 100 * 130 / 4)
        self.assertLess(int((np.abs(z - 220.0) < 1).sum()), 0.1 * blob.sum() / 4)
        self.assertEqual(int((z > 310.0).sum()), 0)


class Search(unittest.TestCase):
    def test_the_part_not_in_the_first_frame_is_found_over_the_table(self):
        from rawshan.scan.object.job import ObjectScanJob
        from rawshan.scan.object.planner import Settings
        from rawshan.scan.object.sim import SimWorld, SimIO
        world = SimWorld.box_on_table(size=(300.0, 200.0, 90.0))
        io = SimIO(world, start_cam_pos=(350.0, -420.0, 310.0), look_at_pt=(350.0, -420.0, 0.0))   # empty table
        job = _run(ObjectScanJob(io, world.table, io.T_flange_depth, tempfile.mkdtemp(prefix="rawshan_obj_"),
                                 Settings(max_views=6)))
        self.assertTrue(any("Ищу деталь" in t for _, t in io.messages), io.messages)
        self.assertGreater(len(job.model.pts), 5000)
        truth, ok = _coverage(world, job.model.pts)
        self.assertGreater(ok[truth[:, 2] > truth[:, 2].max() - 1].mean(), 0.9)


class _SimFrame:
    def __init__(self, depth, color, ir):
        self.depth_mm, self.color_bgr, self.ir_gray = depth, color, ir


class _SimCam:
    """The station's camera, seeing the simulated world from the fake arm's pose."""

    def __init__(self, arm, world):
        from rawshan.hw.camera.intrinsics import Intrinsics
        from rawshan.scan.object.sim import SIM_INTR
        self.arm, self.world = arm, world
        self.intrinsics = Intrinsics(**SIM_INTR)

    def read(self, timeout_ms=200):
        from rawshan.scan.object.sim import SIM_INTR, SIM_T_FLANGE_DEPTH
        time.sleep(0.02)
        d = self.world.render(G.camera_T(self.arm.read_tcp_pose().as_tuple(), SIM_T_FLANGE_DEPTH), SIM_INTR)
        rng = np.random.default_rng()
        tex = (100 + rng.integers(0, 60, d.shape)).astype(np.uint8)          # some texture / IR signal
        return _SimFrame(d, np.dstack([tex, tex, tex]), tex)

    def device_name(self):
        return "SimCam"

    def stop(self):
        pass


class StationRunsIt(unittest.TestCase):
    """The station's side: process gating, the table, the job through the station's camera / pool / moves."""

    def setUp(self):
        import concurrent.futures
        import multiprocessing
        import fakes
        from rawshan.calib import to_base as TB
        from rawshan.scan.object import job as J, store
        from rawshan.scan.object.planner import Settings
        from rawshan.scan.object.sim import SimWorld, SimIO, SIM_T_FLANGE_DEPTH
        self.fakes = fakes
        self._saved = (OT.TABLE_FILE, TB.calibration, J.MOVE_SPEED_MM_S, J.TRANSIT_SPEED_MM_S, J.Settings,
                       store.OBJECTS_DIR)
        tmp = tempfile.mkdtemp(prefix="rawshan_obj_")
        OT.TABLE_FILE = os.path.join(tmp, "object_table.json")        # never the robot's own file
        store.OBJECTS_DIR = os.path.join(tmp, "objects")
        TB.calibration = lambda: (SIM_T_FLANGE_DEPTH, np.eye(4))
        J.MOVE_SPEED_MM_S = J.TRANSIT_SPEED_MM_S = 400.0
        J.Settings = functools.partial(Settings, max_views=3)
        self.world = SimWorld.box_on_table(size=(300.0, 200.0, 80.0))
        self.svc, self.arm = fakes.make_service(calibrated=True)
        self.arm.p[:] = SimIO(self.world, start_cam_pos=(550.0, 40.0, 360.0), look_at_pt=(550.0, 0.0, 80.0)).pose()  # over the part
        self.svc.cam = _SimCam(self.arm, self.world)
        self.pool = self.svc._pool = concurrent.futures.ProcessPoolExecutor(max_workers=2, mp_context=multiprocessing.get_context("spawn"))

    def tearDown(self):
        from rawshan.calib import to_base as TB
        from rawshan.scan.object import job as J, store
        self.svc.shutdown()
        self.pool.shutdown(wait=False, cancel_futures=True)
        (OT.TABLE_FILE, TB.calibration, J.MOVE_SPEED_MM_S, J.TRANSIT_SPEED_MM_S, J.Settings,
         store.OBJECTS_DIR) = self._saved

    def msgs(self, n=4):
        return " | ".join(self.fakes.last_messages(self.svc, n))

    def test_gating_and_the_table_first(self):
        self.svc.command("object_scan")
        time.sleep(0.4)
        self.assertIn("скан детали не используется", self.msgs())          # plaster is selected
        self.svc.command("select_process", process="paint")
        self.svc.command("object_scan")
        time.sleep(0.4)
        self.assertIn("Запомнить стол", self.msgs())
        self.assertIsNone(self.svc.snapshot().get("scan"))

    def test_a_scan_through_the_station(self):
        OT.save(self.world.table)
        self.svc.command("select_process", process="paint")
        self.svc.heartbeat()
        self.svc.command("object_scan")
        self.assertTrue(self.fakes.wait_for(lambda: (self.svc.snapshot().get("scan") or {}).get("kind") == "object",
                                            10, self.svc), self.msgs())
        self.assertTrue(self.fakes.wait_for(lambda: self.svc.snapshot().get("scan") is None, 240, self.svc), self.msgs())
        last = self.svc.snapshot()["object_scan"]["last"]
        self.assertIsNotNone(last, self.msgs(8))
        self.assertEqual(last["shots"], 3)
        self.assertGreater(last["points"], 2000)
        self.assertIn("предел видов", last["why"])
        self.assertGreater(len(self.arm.moves), 0)
        from rawshan.scan.object import store
        self.assertTrue(os.path.isfile(os.path.join(store.OBJECTS_DIR, last["name"], "model.ply")))


if __name__ == "__main__":
    unittest.main()
