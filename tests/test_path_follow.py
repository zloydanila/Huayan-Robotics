"""Dry run of the application path (rawshan/processes/plaster/path_follow.py), no robot (<1 s)."""
import os
import sys
import unittest

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

from rawshan.processes.plaster import path_follow as PF  # noqa: E402
from rawshan.calib.collect import pose_to_T  # noqa: E402

# the wall: plane y = -750 (base), normal +Y (out of the wall, towards the robot)
FLANGE0 = [-150.0, -446.0, 900.0, -90.0, 0.0, -171.0]       # like the real scans: camera looks at -Y
T_FC = np.eye(4)
T_FC[:3, 3] = [-16.4, -70.8, 46.2]


def traj():
    s1 = dict(v=0.0, level=1, surface_mm=9.0, base_mm=[[-300.0, -741.0, 800.0], [0.0, -741.0, 800.0]], pts=[])
    s2 = dict(v=0.0, level=2, surface_mm=45.0, base_mm=[[40.0, -705.0, 800.0], [250.0, -705.0, 800.0]], pts=[])
    return dict(in_base=True, normal_base=[0.0, 1.0, 0.0], passes=[{"pass": 1, "strokes": [s1, s2]}])


class CameraRoute(unittest.TestCase):
    def test_the_camera_axis_goes_through_every_stroke_point_at_the_standoff(self):
        route = PF.camera_route(traj(), FLANGE0, T_FC)
        self.assertEqual(len(route), 8)                            # 2 strokes x (lift, approach, stroke end, lift)
        targets = [traj()["passes"][0]["strokes"][0]["base_mm"][0], traj()["passes"][0]["strokes"][0]["base_mm"][1],
                   traj()["passes"][0]["strokes"][1]["base_mm"][0], traj()["passes"][0]["strokes"][1]["base_mm"][1]]
        on_surface = [route[1], route[2], route[5], route[6]]
        for (pose, _v, _l), P in zip(on_surface, targets):
            T = pose_to_T(pose) @ T_FC                              # camera in base
            C, z = T[:3, 3], T[:3, 2]
            to_p = np.asarray(P) - C
            miss = np.linalg.norm(to_p - (to_p @ z) * z)            # distance of P from the optical axis
            self.assertLess(miss, 1e-6)
            self.assertAlmostEqual(abs(to_p[1]), PF.STANDOFF_MM, delta=1e-6)   # 26 cm from the surface (wall normal = Y)
            self.assertEqual(pose[3:], FLANGE0[3:])                 # the scan's orientation is kept

    def test_backs_off_between_strokes(self):
        route = PF.camera_route(traj(), FLANGE0, T_FC)
        self.assertAlmostEqual(route[0][0][1] - route[1][0][1], PF.LIFT_MM, delta=1e-6)

    def test_refuses_a_path_not_in_robot_coordinates(self):
        with self.assertRaises(ValueError):
            PF.camera_route(dict(in_base="нет", passes=[]), FLANGE0, T_FC)


class Clip(unittest.TestCase):
    def test_strokes_are_cut_to_where_the_arm_was_during_the_scan(self):
        full = PF.camera_route(traj(), FLANGE0, T_FC)
        xs = [p[0][0] for p in full]
        lo = np.array([min(xs) + 150.0, -1e4, -1e4])            # the scan never went this far to -X
        hi = np.array([1e4, 1e4, 1e4])
        st = {}
        cut = PF.camera_route(traj(), FLANGE0, T_FC, clip_box=(lo, hi), stats=st)
        self.assertTrue(all(p[0][0] >= lo[0] - 1e-6 for p in cut))
        self.assertEqual(st.get("strokes"), 2)
        self.assertGreaterEqual(st.get("cut", 0) + st.get("dropped", 0), 1)


    def test_what_is_left_for_hands_is_counted(self):
        from rawshan.processes.plaster.process import reach_summary
        t = traj()
        t["pitch_mm"] = 42.0
        t["passes"][0]["strokes"][0]["pts"] = [[-300.0, 8.0, 1.0], [0.0, 8.0, 1.0]]
        t["passes"][0]["strokes"][1]["pts"] = [[40.0, 8.0, 1.0], [250.0, 8.0, 1.0]]
        full = PF.camera_route(traj(), FLANGE0, T_FC)
        lo = np.array([min(p[0][0] for p in full) + 150.0, -1e4, -1e4])
        st = {}
        PF.camera_route(t, FLANGE0, T_FC, clip_box=(lo, np.array([1e4] * 3)), stats=st)
        self.assertAlmostEqual(st["total_mm"], 510.0)
        miss = st["missed"]
        self.assertTrue(miss)
        self.assertTrue(all(m[1] >= -300.0 - 1e-6 and m[2] <= 0.0 + 1e-6 for m in miss))   # only the left stroke's end
        r = reach_summary(st, t)
        self.assertAlmostEqual(r["robot_m2"] + r["missed_m2"], 510.0 * 42.0 / 1e6, delta=1e-3)
        self.assertGreater(r["missed_l"], 0.0)
        self.assertLess(r["robot_pct"], 100.0)


class IkTrim(unittest.TestCase):
    def test_a_stroke_is_trimmed_to_its_part_away_from_the_singularity(self):
        # J5 falls with X: below 10 deg (red) where the flange X < -250
        ik = lambda p, seed: (0.0, 0.0, 0.0, 0.0, 10.0 + (p[0] + 250.0) * 0.2, 0.0)
        st = {}
        route = PF.camera_route(traj(), FLANGE0, T_FC, stats=st, stroke_filter=PF.ik_stroke_filter(ik, [0.0] * 6))
        self.assertTrue(all(p[0][0] >= -251.0 for p in route), [round(p[0][0]) for p in route])
        self.assertGreaterEqual(st.get("cut", 0), 1)


class Live(unittest.TestCase):
    """The dry run's live view: where the camera looks on the plan, the strokes in the picture."""

    def view(self):
        st = {}
        route = PF.camera_route(traj(), FLANGE0, T_FC, stats=st)
        frame = (np.array([0.0, -750.0, 0.0]), np.array([1.0, 0, 0]), np.array([0, 0, 1.0]), np.array([0, 1.0, 0]))
        K = np.array([[841.0, 0, 640.0], [0, 936.0, 400.0], [0, 0, 1]])
        return route, st["segments"], PF.LiveView(st["segments"], np.eye(4), frame, T_FC, K, np.zeros(5))

    def test_the_cross_lands_on_the_stroke_point_on_the_plan(self):
        route, segs, lv = self.view()
        sg = segs[0]                                   # level 1, surface 9 mm, from x = -300 to 0 at z = 800
        u, v = lv.cross_uv(route[1][0], sg["surface_mm"])
        self.assertAlmostEqual(u, -300.0, delta=0.01)
        self.assertAlmostEqual(v, 800.0, delta=0.01)

    def test_the_point_the_camera_looks_at_is_in_the_middle_of_the_picture(self):
        route, segs, lv = self.view()
        lines = dict(lv.project(route[2][0], 1280, 800))   # the camera at the END of stroke 0
        x, y = lines[0][-1]
        self.assertAlmostEqual(x, 640.0, delta=0.5)
        self.assertAlmostEqual(y, 400.0, delta=0.5)


class PointAt(unittest.TestCase):
    def test_the_camera_axis_goes_through_the_picked_point(self):
        P = np.array([-120.0, -748.0, 830.0])
        pose = PF.camera_pose_for_point(P, [0.0, 1.0, 0.0], FLANGE0, T_FC)
        T = pose_to_T(pose) @ T_FC
        to_p = P - T[:3, 3]
        z = T[:3, 2]
        self.assertLess(np.linalg.norm(to_p - (to_p @ z) * z), 1e-6)
        self.assertAlmostEqual(abs(to_p[1]), PF.STANDOFF_MM, delta=1e-6)


class ClickMiss(unittest.TestCase):
    def test_a_click_off_the_centre_gives_the_miss_in_mm_on_the_wall(self):
        from rawshan.calib import to_base as TB
        K = np.array([[841.0, 0, 640.0], [0, 936.0, 400.0], [0, 0, 1]])
        P = np.array([-120.0, -748.0, 830.0])
        pose = PF.camera_pose_for_point(P, [0.0, 1.0, 0.0], FLANGE0, T_FC)
        _, m0 = TB.miss_from_click(pose, T_FC, K, None, 640.0, 400.0, P, [0, 1.0, 0])
        self.assertLess(np.linalg.norm(m0), 1e-6)                      # clicked the centre: no miss
        _, m = TB.miss_from_click(pose, T_FC, K, None, 740.0, 400.0, P, [0, 1.0, 0])
        T = pose_to_T(pose) @ T_FC
        along = m @ T[:3, 0]                                           # along the camera's image-right
        dist = abs((P - T[:3, 3]) @ T[:3, 2])                          # distance along the optical axis
        # 100 px at fx = 841 ~ 0.119 rad; the camera is turned ~9 deg to the wall -> a little more on the wall
        self.assertAlmostEqual(along, 100.0 / 841.0 * dist, delta=1.5)
        self.assertAlmostEqual(abs(m @ np.array([0, 1.0, 0])), 0.0, delta=1e-6)   # stays on the wall plane


class Tilt(unittest.TestCase):
    def test_a_stroke_red_at_the_scan_orientation_goes_whole_with_the_camera_turned(self):
        # wrist singularity left of x = -250 -- but only at the scan's orientation (rz as in FLANGE0)
        def ik(p, seed):
            turned = abs(((p[5] - FLANGE0[5]) + 180) % 360 - 180) > 5 or abs(p[3] - FLANGE0[3]) > 5 or abs(p[4] - FLANGE0[4]) > 5
            return (0.0, 0.0, 0.0, 0.0, 40.0 if turned else 10.0 + (p[0] + 250.0) * 0.2, 0.0)
        st = {}
        route = PF.camera_route(traj(), FLANGE0, T_FC, stats=st, stroke_filter=PF.ik_stroke_filter(ik, [0.0] * 6))
        self.assertGreaterEqual(st.get("tilted", 0), 1, st)
        self.assertEqual(st.get("dropped", 0), 0, st)
        # the tilted stroke still has the camera axis through its points at the standoff
        P = traj()["passes"][0]["strokes"][0]["base_mm"][0]
        T = pose_to_T(route[1][0]) @ T_FC
        to_p = np.asarray(P) - T[:3, 3]
        z = T[:3, 2]
        self.assertLess(np.linalg.norm(to_p - (to_p @ z) * z), 1e-6)
        self.assertAlmostEqual(abs(to_p[1]), PF.STANDOFF_MM, delta=1e-6)
        self.assertNotEqual([round(v, 3) for v in route[1][0][3:]], [round(v, 3) for v in FLANGE0[3:]])


class KnownFreeSpace(unittest.TestCase):
    def test_clip_to_the_union_of_two_boxes(self):
        a, b = np.array([0.0, 0, 0]), np.array([100.0, 0, 0])
        boxes = [(np.array([-5.0, -5, -5]), np.array([40.0, 5, 5])), (np.array([35.0, -5, -5]), np.array([70.0, 5, 5]))]
        t0, t1 = PF._clip_to_boxes(a, b, boxes)
        self.assertAlmostEqual(t0, 0.0)
        self.assertAlmostEqual(t1, 0.7)                     # through both overlapping boxes, not beyond 70

    def test_no_waypoint_leaves_the_free_space_even_with_turns(self):
        def ik(p, seed):                                    # red at the scan orientation, fine when turned
            turned = abs(((p[5] - FLANGE0[5]) + 180) % 360 - 180) > 5 or abs(p[3] - FLANGE0[3]) > 5 or abs(p[4] - FLANGE0[4]) > 5
            return (0.0, 0.0, 0.0, 0.0, 40.0 if turned else 5.0, 0.0)
        full = PF.camera_route(traj(), FLANGE0, T_FC)
        P = np.array([q[0][:3] for q in full])
        lo, hi = P.min(axis=0) - 1.0, P.max(axis=0) + 1.0
        lo[0] += 100.0                                      # the scan never went to the left 10 cm of the strokes
        st = {}
        route = PF.camera_route(traj(), FLANGE0, T_FC, clip_box=(lo, hi), stats=st,
                                stroke_filter=PF.ik_stroke_filter(ik, [0.0] * 6))
        for pose, _v, label in route:
            self.assertTrue(PF._inside(np.array(pose[:3]), [(lo, hi)]), (label, pose[:3]))


class RouteCheck(unittest.TestCase):
    def run_check(self, ik):
        route = PF.camera_route(traj(), FLANGE0, T_FC)
        gen = PF.route_check(route, ik, FLANGE0, [0.0] * 6)
        while True:
            try:
                next(gen)
            except StopIteration as s:
                return s.value

    def test_all_reachable(self):
        rep = self.run_check(lambda p, seed: (p[0] * 0.01, p[2] * 0.01, 0.0, 0.0, 60.0, 0.0))
        self.assertEqual(rep["worst"], "ok", rep)

    def test_unreachable_far_left_is_red(self):
        rep = self.run_check(lambda p, seed: None if p[0] < -200 else (p[0] * 0.01, 0.0, 0.0, 0.0, 60.0, 0.0))
        self.assertEqual(rep["worst"], "bad")
        self.assertIn("недостижимо", rep["issues"][0][1])


if __name__ == "__main__":
    unittest.main()
