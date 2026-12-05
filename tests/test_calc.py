"""Pure calculations, no robot / camera / saved scans: plaster fill plan, joining two
patches of a synthetic wall, camera axes (Procrustes), serpentine neighbours (~30 s)."""
import math
import os
import sys
import unittest

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

from rawshan.processes.plaster import fill_plan as FP  # noqa: E402
from rawshan.scan import camera_axes as CA  # noqa: E402
from rawshan.scan import scan_region as SR  # noqa: E402
from rawshan.processes.plaster import surface3d as S3  # noqa: E402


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
        # scan 2026-11-18 10:01: a ~45 mm feature with a sharp edge must stay in the plan (it turned out
        # to be a pilaster: since 2026-11-26 it is plastered as its own level, or -- if it is the
        # larger part -- the lower part is filled up to it)
        h = np.zeros((150, 200))
        h[:, 100:] = 45.0
        p = FP.compute_fill_plan(h, 2.0, min_layer_mm=5.0)
        self.assertEqual(p["not_wall_cm2"], 0.0)
        self.assertTrue(len(p["levels"]) == 2 or p["t_max_mm"] > 45.0, p["levels"])


class Trajectory(unittest.TestCase):
    def setUp(self):
        from rawshan.processes.plaster import trajectory as TR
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
        last = tr["passes"][-1]["strokes"]
        self.assertEqual(len(last), len({s["v"] for s in last}))   # one stroke per strip: the 4 mm hole didn't break it
        self.assertGreaterEqual(len(last), tr["strips"] - 1)          # (the top band past the trimmed edge: no data)
        self.assertTrue(all(p[1] <= 10.0 for ps in tr["passes"] for s in ps["strokes"] for p in s["pts"]))

    def test_deepest_first_and_the_last_pass_is_continuous(self):
        tr = self.TR.plan_trajectory(self.plan["thickness_mm"], self.extent, 2.0, 60.0, 10.0)
        u_of = lambda ps: [q[0] for s in ps["strokes"] for q in s["pts"]]
        first, last = tr["passes"][0], tr["passes"][-1]
        self.assertTrue(all(115 <= u <= 285 for u in u_of(first)))     # only the dip (u 120..280 mm)
        self.assertGreater(min(u_of(last)), -1)
        self.assertLess(min(u_of(last)), 30)                            # ... the last one edge to edge
        self.assertGreater(max(u_of(last)), 370)
        lay_last = [q[1] for s in last["strokes"] for q in s["pts"]]
        self.assertGreater(min(lay_last), 4.0)                         # >= ~min layer everywhere: under the rule

    def test_strips_overlap(self):
        a = self.TR.plan_trajectory(self.plan["thickness_mm"], self.extent, 2.0, 60.0, 10.0, overlap=0.0)
        b = self.TR.plan_trajectory(self.plan["thickness_mm"], self.extent, 2.0, 60.0, 10.0, overlap=0.3)
        vs = sorted({s["v"] for s in b["passes"][-1]["strokes"]})
        self.assertAlmostEqual(vs[1] - vs[0], 42.0, delta=0.01)
        self.assertGreater(b["strips"], a["strips"])
        self.assertAlmostEqual(b["litres"], a["litres"], delta=0.03 * a["litres"])     # the same plaster
        self.assertLess(b["max_flow_l_min"], a["max_flow_l_min"])

    def test_time_counts_the_wait_between_passes_and_constant_flow_speeds(self):
        tr = self.TR.plan_trajectory(self.plan["thickness_mm"], self.extent, 2.0, 60.0, 10.0, set_min=40)
        self.assertEqual(tr["wait_s"], 2 * 40 * 60)
        self.assertEqual(tr["total_time_s"], tr["time_s"] + tr["wait_s"])
        sp = [v for ps in tr["passes"] for s in ps["strokes"] for v in s["speeds"]]
        self.assertGreaterEqual(min(sp), 100.0)
        self.assertLessEqual(max(sp), 300.0)
        self.assertLess(tr["const_flow_lay_time_s"], tr["lay_time_s"] + 1)


class ReportNumbers(unittest.TestCase):
    def test_map_title_and_tiles_use_the_same_numbers(self):
        from rawshan.processes.plaster.report import wall_stats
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
        from rawshan.scan.patch_merge import register_patches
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


class CornerRotation(unittest.TestCase):
    def test_same_pose_is_zero(self):
        p = (0, 0, 0, 180, 0, 90)
        self.assertAlmostEqual(SR.rotation_diff_deg(p, p), 0.0, places=6)

    def test_other_euler_triple_of_the_same_orientation_is_zero(self):
        # (Rx+180, 180-Ry, Rz+180) is the same orientation written differently
        self.assertAlmostEqual(SR.rotation_diff_deg((0, 0, 0, 10, 20, 30), (0, 0, 0, 190, 160, 210)), 0.0, places=6)

    def test_three_degrees_is_three_degrees(self):
        self.assertAlmostEqual(SR.rotation_diff_deg((0, 0, 0, 180, 0, 90), (0, 0, 0, 180, 0, 93)), 3.0, places=6)


class HeightmapOrientation(unittest.TestCase):
    """+ = towards the camera and u = image-right, whichever way RANSAC's normal points (2026-11-26)."""

    def cloud(self):
        import open3d as o3d
        rng = np.random.default_rng(0)
        x, y = rng.uniform(-0.15, 0.15, 60000), rng.uniform(-0.1, 0.1, 60000)
        z = np.full_like(x, 0.27)
        bump = (x > 0.08) & (np.abs(y) < 0.05)                  # on the image RIGHT, 20 mm towards the camera
        z[bump] -= 0.020
        pc = o3d.geometry.PointCloud()
        pc.points = o3d.utility.Vector3dVector(np.c_[x, y, z])
        return pc

    def test_bump_is_positive_and_on_the_right_for_both_normal_signs(self):
        from rawshan.scan import wall_heightmap as WH
        real_fit = WH.fit_reference_plane
        for flip in (1, -1):
            def fit(pcd, *a, flip=flip, **kw):
                return tuple(flip * v for v in real_fit(pcd, *a, **kw))
            WH.fit_reference_plane = fit
            try:
                hm = WH.compute_wall_heightmap(self.cloud())
            finally:
                WH.fit_reference_plane = real_fit
            h = hm["heightmap_mm"]
            right, left = np.nanmedian(h[:, -20:]), np.nanmedian(h[:, :20])
            self.assertGreater(np.nanmax(h), 15.0, f"flip {flip}: the bump must be + (towards the camera)")
            self.assertGreater(np.nanpercentile(h[:, -40:], 90), np.nanpercentile(h[:, :40], 90) + 10, f"flip {flip}: bump on the right")


class ReferencePlane(unittest.TestCase):
    def test_a_step_running_at_an_angle_does_not_tilt_the_reference(self):
        """Two parallel levels, the step edge diagonal: the reference must be parallel to the levels
        (scan 2026-11-26 04:28), not a diagonal through both."""
        import open3d as o3d
        from rawshan.scan import wall_heightmap as WH
        rng = np.random.default_rng(1)
        x, y = rng.uniform(-0.3, 0.3, 120000), rng.uniform(-0.18, 0.18, 120000)
        edge = 0.05 + 0.25 * y                                   # diagonal step edge
        z = 0.27 - 0.07 * x - np.where(x > edge, 0.035, 0.0)     # wall tilted 4 deg to the camera, +35 mm step
        z = z + rng.normal(0, 0.0004, z.size)
        pc = o3d.geometry.PointCloud()
        pc.points = o3d.utility.Vector3dVector(np.c_[x, y, z])
        a, b, c, d = WH.orient_plane_to_viewpoint(WH.fit_reference_plane(pc))
        n = np.array([a, b, c]) / np.linalg.norm([a, b, c])
        true = np.array([0.07, 0.0, 1.0])
        true /= -np.linalg.norm(true)
        self.assertLess(np.degrees(np.arccos(min(1.0, n @ true))), 0.5)


class Levels(unittest.TestCase):
    """A pilaster in front of the wall: each level plastered to its own plane (2026-11-26)."""

    def pilaster(self):
        u = np.arange(300)[None, :] * np.ones((150, 1))
        rng = np.random.default_rng(2)
        return np.clip((u - 180) * 3.0, 0, 38) + rng.normal(0, 0.3, (150, 300))   # right 40%: +38 mm, steep edge

    def test_each_level_gets_its_own_plane(self):
        p = FP.compute_fill_plan(self.pilaster(), 2.0, 5.0)
        self.assertEqual(len(p["levels"]), 2)
        self.assertAlmostEqual(p["levels"][1]["offset_mm"], 38.0, delta=2.0)
        self.assertLess(p["t_max_mm"], 15.0)                 # not 43 mm: the wall is not buried to the pilaster face
        self.assertGreater(p["edge_cm2"], 0.0)

    def test_strokes_do_not_cross_the_edge_and_carry_their_surface(self):
        from rawshan.processes.plaster import trajectory as TR
        p = FP.compute_fill_plan(self.pilaster(), 2.0, 5.0)
        tr = TR.plan_trajectory(p["thickness_mm"], (0, 600, 0, 300), 2.0, 60.0, 10.0, level_map=p["level_map"],
                                level_surface_mm={L["n"]: L["target_offset_mm"] for L in p["levels"]})
        strokes = [st for ps in tr["passes"] for st in ps["strokes"]]
        self.assertEqual({st["level"] for st in strokes}, {1, 2})
        for st in strokes:
            us = [q[0] for q in st["pts"]]
            self.assertTrue(max(us) < 375 or min(us) > 355, "a stroke crosses the pilaster edge at u = 360..385 mm")
        surf = {st["level"]: st["surface_mm"] for st in strokes}
        self.assertAlmostEqual(surf[2] - surf[1], 38.0, delta=3.0)


class OtherSurface(unittest.TestCase):
    def test_pilaster_behind_a_steep_edge_is_not_wall_but_a_gentle_bulge_is(self):
        u = np.arange(300)[None, :] * np.ones((150, 1))
        wall = np.zeros((150, 300))
        pil = wall + np.clip((u - 280) * 3.0, 0, 47)            # +47 mm at the right edge, 70 deg ramp
        hump = wall + 45 * np.exp(-((u - 150) / 40.0) ** 2)     # 45 mm bulge, gentle
        p = FP.compute_fill_plan(pil, 2.0, 5.0)
        self.assertGreater(p["not_wall_cm2"], 10)
        self.assertLess(p["t_max_mm"], 10)                      # the wall itself is flat: ~ min layer
        q = FP.compute_fill_plan(hump, 2.0, 5.0)
        self.assertEqual(q["not_wall_cm2"], 0.0)
        self.assertGreater(q["t_max_mm"], 40)

    def test_a_wide_steep_step_of_the_wall_stays_wall(self):
        u = np.arange(300)[None, :] * np.ones((150, 1))
        step = np.clip((u - 160) * 3.0, 0, 45)                  # right 45% of the map 45 mm out, steep edge
        p = FP.compute_fill_plan(step, 2.0, 5.0)
        self.assertEqual(p["not_wall_cm2"], 0.0)
        self.assertEqual(len(p["levels"]), 2)                  # kept, as its own level


class ReachCheck(unittest.TestCase):
    """Reachability check before the arm moves (scan_region.reach_job / shift_job), on a fake IK."""

    @staticmethod
    def plan():
        # 3 x 2 frames, x = base X, y = base Z, corner A at the origin
        return SR.plan_grid((0, 0, 0, 180, 0, 90), (200, 0, 100, 180, 0, 90), 0, 2, 100.0, 100.0)

    @staticmethod
    def ik_factory(j5_of_pose, reach_mm=1000.0):
        def ik(pose, seed):
            if math.dist(pose[:3], (0, 0, 0)) > reach_mm:
                return None
            return (pose[0] * 0.05, pose[1] * 0.05, pose[2] * 0.05, 0.0, j5_of_pose(pose), 0.0)
        return ik

    def test_all_clear_far_from_singularity(self):
        rep = SR.run_job(SR.reach_job(self.plan(), self.ik_factory(lambda p: 60.0), (0, 0, 0, 180, 0, 90), [0] * 6))
        self.assertEqual(rep.worst, "ok")
        self.assertEqual(rep.counts(), {"ok": 6, "warn": 0, "bad": 0})

    def test_wrist_singularity_is_red_and_close_is_yellow(self):
        # J5 falls with X: 60 deg at x=0, 15 deg at x=100 (yellow), -30 deg at x=200 (crosses 0 -> red)
        rep = SR.run_job(SR.reach_job(self.plan(), self.ik_factory(lambda p: 60.0 - 0.45 * p[0]),
                                      (0, 0, 0, 180, 0, 90), [0] * 6))
        first_row = [p.status for p in rep.points if p.row == 0]   # path issues go to the frame driven to
        self.assertEqual(first_row, ["ok", "warn", "bad"])
        self.assertIn("J5", rep.points[2].reason)

    def test_joint_flip_on_the_path_is_red_even_if_both_frames_are_fine(self):
        # the wrist flips by 170 deg in the middle of the first row: both ends look fine
        def ik(pose, seed):
            flip = 170.0 if 40.0 < pose[0] < 60.0 and pose[2] < 1 else 0.0
            return (0.0, 0.0, 0.0, flip, 60.0, 0.0)
        rep = SR.run_job(SR.reach_job(self.plan(), ik, (0, 0, 0, 180, 0, 90), [0] * 6))
        self.assertEqual(rep.points[1].status, "bad")
        self.assertIn("по пути", rep.points[1].reason)

    def test_unreachable(self):
        rep = SR.run_job(SR.reach_job(self.plan(), self.ik_factory(lambda p: 60.0, reach_mm=150.0),
                                      (0, 0, 0, 180, 0, 90), [0] * 6))
        self.assertTrue(any(p.status == "bad" and "недостижимо" in p.reason for p in rep.points))

    def test_joint_limit(self):
        def ik(pose, seed):
            return (0.0, 0.0, 0.0, 0.0, 60.0, -357.0)          # J6 3 deg from -360
        rep = SR.run_job(SR.reach_job(self.plan(), ik, (0, 0, 0, 180, 0, 90), [0] * 6,
                                      limits=((-360,) * 6, (360,) * 6)))
        self.assertEqual(rep.worst, "bad")
        self.assertIn("J6", rep.points[0].reason)

    def test_depth_variants_are_checked(self):
        # fine at the corner distance, unreachable 40 mm nearer to the wall (+Y)
        def ik(pose, seed):
            return None if pose[1] > 20 else (0.0, 0.0, 0.0, 0.0, 60.0, 0.0)
        rep = SR.run_job(SR.reach_job(self.plan(), ik, (0, 0, 0, 180, 0, 90), [0] * 6, depth_axis=1, depth_sign=1))
        self.assertEqual(rep.worst, "bad")
        self.assertIn("ближе к стене", rep.points[0].reason)

    def test_suggests_the_smallest_shift_that_clears_the_frames(self):
        # singular for x > 150: the right column is bad -> shift left by 10 cm clears it
        ik = self.ik_factory(lambda p: 5.0 if p[0] > 150 else 60.0)
        def shift_pose(p, dx, dy):
            q = list(p)
            q[0] += dx
            q[2] += dy
            return tuple(q)
        best = SR.run_job(SR.shift_job(self.plan(), ik, [0] * 6, None, shift_pose, SR.shift_candidates()))
        self.assertEqual(best, (-100.0, 0.0))

    def test_job_yields_progress_one_ik_call_at_a_time(self):
        calls = []
        def ik(pose, seed):
            calls.append(1)
            return (0.0, 0.0, 0.0, 0.0, 60.0, 0.0)
        gen = SR.reach_job(self.plan(), ik, (0, 0, 0, 180, 0, 90), [0] * 6)
        done, total = next(gen)
        self.assertEqual((done, len(calls)), (1, 2))          # + the solve at the start pose
        self.assertGreater(total, 6)

    def test_joint_speed_against_the_controller_limit(self):
        # J4 turns 0.3 deg per mm (below the jump check): at the scan's 100 mm/s that is 30 deg/s
        def ik(pose, seed):
            return (0.0, 0.0, 0.0, pose[0] * 0.3, 60.0, 0.0)
        run = lambda vmax: SR.run_job(SR.reach_job(self.plan(), ik, (0, 0, 0, 180, 0, 90), [0] * 6,
                                                   joint_vmax=(vmax,) * 6, speeds=(30.0, 100.0)))
        self.assertEqual(run(180.0).worst, "ok")              # 17% of 180 deg/s
        slow = run(25.0)                                       # 120% of 25 deg/s
        self.assertEqual(slow.worst, "bad")
        self.assertTrue(any("J4" in p.reason and "скорости" in p.reason for p in slow.points))
        self.assertGreater(slow.to_dict()["max_speed_pct"], 100)

    def test_cartesian_range_and_safe_plane(self):
        ik = self.ik_factory(lambda p: 60.0)
        start = (0, 0, 0, 180, 0, 90)
        box = dict(xyz_min=(-1800, -1800, -1800), xyz_max=(150, 1800, 1800))     # X ends at 150: the 3rd column is out
        rep = SR.run_job(SR.reach_job(self.plan(), ik, start, [0] * 6, space=box))
        self.assertEqual(rep.points[2].status, "bad")
        self.assertIn("рабочей зоны", rep.points[2].reason)
        plane = dict(planes=[dict(name="пол", p=(0, 0, 50), n=(0, 0, -1))])       # allowed: z <= 50
        rep = SR.run_job(SR.reach_job(self.plan(), ik, start, [0] * 6, space=plane))
        self.assertEqual([p.status for p in rep.points if p.row == 1], ["bad"] * 3)
        self.assertIn("пол", rep.points[3].reason)



class LiveProbe(unittest.TestCase):
    """Which way along the wall the arm can go from the current pose (scan_region.live_probe_job)."""

    def test_singular_to_the_right_only(self):
        # wall right = base -X, up = base +Z; J5 falls to 0 at 10 cm to the right
        def ik(pose, seed):
            return (0.0, 0.0, 0.0, 0.0, 25.0 + 0.25 * pose[0], 0.0)
        res = SR.run_job(SR.live_probe_job(ik, (0, 0, 0, 180, 0, 90), [0] * 6, None, (0, -1), (2, 1)))
        self.assertEqual(res["dirs"]["right"][0], "bad")
        self.assertIn("J5", res["dirs"]["right"][1])
        self.assertEqual(res["dirs"]["left"][0], "ok")
        self.assertEqual(res["dirs"]["up"][0], "ok")
        self.assertEqual(res["dirs"]["down"][0], "ok")
        self.assertAlmostEqual(res["j5"], 25.0)
        self.assertEqual(res["here"][0], "ok")

    def test_unreachable_direction(self):
        def ik(pose, seed):
            return None if pose[2] > 50 else (0.0, 0.0, 0.0, 0.0, 60.0, 0.0)
        res = SR.run_job(SR.live_probe_job(ik, (0, 0, 0, 180, 0, 90), [0] * 6, None, (0, -1), (2, 1)))
        self.assertEqual(res["dirs"]["up"][0], "bad")
        self.assertIn("недостижимо", res["dirs"]["up"][1])
        self.assertEqual(res["dirs"]["down"][0], "ok")

    def test_about_twenty_ik_calls(self):
        calls = []
        def ik(pose, seed):
            calls.append(1)
            return (0.0, 0.0, 0.0, 0.0, 60.0, 0.0)
        SR.run_job(SR.live_probe_job(ik, (0, 0, 0, 180, 0, 90), [0] * 6, None, (0, -1), (2, 1)))
        self.assertEqual(len(calls), 1 + 4 * SR.LIVE_PROBE_STEPS)


class Surface3D(unittest.TestCase):
    def test_thin_step_keeps_the_longer_side_under_the_limit(self):
        self.assertEqual(S3.thin_step((200, 400)), 2)
        self.assertEqual(S3.thin_step((400, 200)), 2)
        self.assertEqual(S3.thin_step((100, 50)), 1)
        self.assertEqual(S3.thin_step((10, 1000)), 4)

    def test_payload_is_thinned_and_json_ready(self):
        import json
        h = np.zeros((400, 800), dtype=np.float32)
        h[0, 0] = np.nan
        h[200, 400] = 6.0
        p = S3.surface_payload(h, (0, 1600, 0, 800), 2.0, thickness=h + 5.0)
        self.assertLessEqual(max(p["nx"], p["ny"]), S3.MAX_CELLS)
        self.assertEqual((p["ny"], p["nx"]), (100, 200))          # step 4
        self.assertEqual(p["cell_mm"], 8.0)
        self.assertIsNone(p["height"][0][0])                      # NaN -> None
        self.assertIsNone(p["relief"])                            # not given
        self.assertEqual(len(p["thickness"]), p["ny"])
        self.assertEqual((p["h_min"], p["h_max"]), (0.0, 6.0))
        json.dumps(p)                                             # must not raise

    def test_erode_drops_a_rim_around_holes_and_borders(self):
        m = np.ones((7, 9), dtype=bool)
        m[3, 4] = False
        e = S3.erode(m, 1)
        self.assertFalse(e[0].any() or e[:, 0].any())              # image border
        self.assertFalse(e[2, 4] or e[3, 3] or e[3, 5] or e[4, 4])  # around the hole
        self.assertTrue(e[1, 1] and e[5, 7])

    def test_empty_scan_has_no_min_max(self):
        p = S3.surface_payload(np.full((10, 10), np.nan), (0, 20, 0, 20), 2.0)
        self.assertIsNone(p["h_min"])
        self.assertIsNone(p["h_max"])


if __name__ == "__main__":
    unittest.main()
