"""Max area from one robot stand (scan_region.reach_map_job / largest_scan_rect), on a fake IK.

Wall frame as on the robot: right = base -Y, up = base +Z, towards the wall = base +X.
The fake IK gives J5 as a function of where the camera centre is on the wall.
"""
import math
import os
import sys
import unittest

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "modules", "wall_scan_test"))

import scan_region as SR  # noqa: E402

START = (500.0, 0.0, 800.0, 180.0, 0.0, 90.0)
RIGHT, UP = (1, -1), (2, 1)
FRAME_W, FRAME_H = 348.0, 218.0                 # Ferret depth frame at 260 mm
STEP_X, STEP_Y = FRAME_W * 0.35, FRAME_H * 0.35  # 65 % overlap


def wall_xy(pose):
    """(right, up) of a pose relative to START, mm."""
    return -(pose[1] - START[1]), pose[2] - START[2]


def fake_ik(j5_of=lambda x, y: 60.0, reach_mm=10000.0, flip=None):
    """j5_of(right, up) in deg; poses farther than reach_mm from START -> unreachable;
    flip(right, up) -> True where the wrist is on the other branch (J4/J6 + 170 deg)."""
    def ik(pose, seed):
        x, y = wall_xy(pose)
        if math.hypot(x, y) > reach_mm:
            return None
        f = 170.0 if flip is not None and flip(x, y) else 0.0
        return (x * 0.05, y * 0.05, (pose[0] - START[0]) * 0.05, f, j5_of(x, y), f)
    return ik


def run(ik, **kw):
    kw.setdefault("depth_axis", 0)
    return SR.run_job(SR.reach_map_job(ik, START, [0] * 6, None, RIGHT, UP, **kw))


def rect(area, allow_warn=False):
    return SR.largest_scan_rect(area, FRAME_W, FRAME_H, STEP_X, STEP_Y, allow_warn=allow_warn)


def cell(area, x_mm, y_mm):
    c = area["nx"] + int(round(x_mm / area["cell_mm"]))
    r = area["ny"] + int(round(y_mm / area["cell_mm"]))
    return area["status"][r][c]


class ReachMap(unittest.TestCase):
    def test_everything_reachable(self):
        a = run(fake_ik())
        self.assertTrue(all(s == "ok" for row in a["status"] for s in row))
        self.assertEqual(len(a["status"]), 2 * a["ny"] + 1)
        self.assertEqual(len(a["status"][0]), 2 * a["nx"] + 1)

    def test_singularity_line_is_red_and_not_crossed(self):
        # J5 falls to the right: 60 deg here, 20 at 200 mm, 10 at 250 mm, 0 at 300 mm
        a = run(fake_ik(j5_of=lambda x, y: 60.0 - 0.2 * x))
        self.assertEqual(cell(a, 0, 0), "ok")
        self.assertEqual(cell(a, 200, 0), "ok")         # |J5| = 20: not below the warning threshold
        self.assertEqual(cell(a, 250, 0), "warn")       # 10 <= |J5| < 20
        self.assertEqual(cell(a, 300, 0), "bad")        # |J5| < 10
        self.assertIsNone(cell(a, 400, 0))              # behind the red line: never probed
        self.assertEqual(cell(a, -400, 0), "ok")

    def test_out_of_reach(self):
        a = run(fake_ik(reach_mm=300.0))
        self.assertEqual(cell(a, 250, 0), "ok")
        self.assertEqual(cell(a, 300, 0), "warn")       # next to unreachable: one-cell margin
        self.assertIn("запас", a["why"][a["ny"]][a["nx"] + 6])
        self.assertEqual(cell(a, 350, 0), "bad")
        self.assertIn("недостижимо", a["why"][a["ny"]][a["nx"] + 7])

    def test_wrist_flip_between_neighbours_is_red(self):
        a = run(fake_ik(flip=lambda x, y: x < -175.0))
        self.assertEqual(cell(a, -100, 0), "ok")
        self.assertEqual(cell(a, -150, 0), "warn")      # margin
        self.assertEqual(cell(a, -200, 0), "bad")
        self.assertIn("J4", a["why"][a["ny"]][a["nx"] - 4])

    def test_depth_check(self):
        # 40 mm nearer to the wall is out of reach above 300 mm
        def ik(pose, seed):
            x, y = wall_xy(pose)
            if pose[0] > START[0] + 1 and y > 300:
                return None
            return (0, 0, 0, 0, 60.0, 0)
        a = run(ik)
        self.assertEqual(cell(a, 0, 250), "ok")
        self.assertEqual(cell(a, 0, 300), "warn")       # margin
        self.assertEqual(cell(a, 0, 350), "bad")
        self.assertIn("ближе к стене", a["why"][a["ny"] + 7][a["nx"]])

    def test_current_pose_unreachable(self):
        a = run(lambda pose, seed: None)
        self.assertEqual(a["status"][a["ny"]][a["nx"]], "bad")
        self.assertEqual(a["calls"], 1)
        self.assertIsNone(rect(a))

    def test_job_yields_progress(self):
        gen = SR.reach_map_job(fake_ik(), START, [0] * 6, None, RIGHT, UP, half_w_mm=100, half_h_mm=100)
        steps = []
        try:
            while True:
                steps.append(next(gen))
        except StopIteration as stop:
            res = stop.value
        self.assertEqual(len(steps), res["calls"])
        self.assertEqual(steps[-1][0], 25)              # 5 x 5 cells, no depth axis


class AllFourCorners(unittest.TestCase):
    """The camera at any corner of the wanted area: down-right after moving the robot right
    (start at the top-left corner), up-left after moving it up (start at the bottom-right)..."""

    def probe(self, sx, sy, ik=None):
        seen = []
        base = ik or (lambda pose, seed: (0, 0, 0, 0, 60.0, 0))

        def spy(pose, seed):
            seen.append(wall_xy(pose))
            return base(pose, seed)
        a = run(spy, corner=(sx, sy))
        return a, seen

    def test_only_the_chosen_quadrant_is_probed(self):
        for sx, sy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
            a, seen = self.probe(sx, sy)
            self.assertTrue(all(x * sx >= -1e-6 and y * sy >= -1e-6 for x, y in seen), (sx, sy))
            st = a["status"]
            self.assertIsNotNone(st[a["ny"]][a["nx"]])
            self.assertEqual(a["corner"], (sx, sy))

    def test_rect_has_the_camera_at_its_corner(self):
        for sx, sy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
            r = rect(self.probe(sx, sy)[0])
            xs, ys = (r["dx0_mm"], r["dx1_mm"]), (r["dy0_mm"], r["dy1_mm"])
            self.assertIn(0.0, xs)
            self.assertIn(0.0, ys)
            self.assertGreater(max(xs, key=abs) * sx, 0, (sx, sy))
            self.assertGreater(max(ys, key=abs) * sy, 0, (sx, sy))

    def test_down_right_stops_at_a_singularity_below(self):
        # J5 falls going down: 60 deg here, 20 at 200 mm below (still green), 10 at 250 mm (yellow)
        ik = fake_ik(j5_of=lambda x, y: 60.0 + 0.2 * y)
        r = rect(self.probe(1, -1, ik)[0])
        self.assertGreaterEqual(r["dy0_mm"], -200.0)           # never into the yellow at 250 below
        self.assertEqual(r["dy1_mm"], 0.0)
        self.assertEqual(r["rows"] % 2, 1)

    def test_odd_rows_so_the_scan_ends_in_the_opposite_corner(self):
        for sx, sy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
            for reach in (250.0, 400.0, 2000.0):
                r = rect(self.probe(sx, sy, fake_ik(reach_mm=reach))[0])
                self.assertEqual(r["rows"] % 2, 1, (sx, sy, reach, r["rows"]))

    def test_up_left_after_moving_up(self):
        ik = fake_ik(reach_mm=400.0)
        a, seen = self.probe(-1, 1, ik)
        r = rect(a)
        self.assertEqual((r["dx1_mm"], r["dy0_mm"]), (0.0, 0.0))   # camera = bottom-right corner
        self.assertLess(r["dx0_mm"], 0)
        self.assertGreater(r["dy1_mm"], 0)


class MoveBudget(unittest.TestCase):
    """How far the robot may be moved to go on from where the scan ended."""

    def test_budget_from_the_reach_back_along_the_wall(self):
        # arm reaches 600 mm left of the end point, then nothing; moving right
        end = list(START)

        def ik(pose, seed):
            x, _ = wall_xy(pose)
            return None if x < -600.0 else (x * 0.05, 0, 0, 0, 60.0, 0)
        res = SR.run_job(SR.move_budget_job(ik, end, ik(end, None), None, RIGHT[0], RIGHT[1]))
        self.assertEqual(res["reach_mm"], 600.0)
        self.assertEqual(res["budget_mm"], 600.0 - SR.RELOC_INSIDE_MM - SR.MOVE_PROBE_STEP_MM)
        self.assertIn("недостижимо", res["why"])

    def test_elbow_limit_counts(self):
        def ik(pose, seed):
            x, _ = wall_xy(pose)
            j = [0.0, 0.0, 0.0, 0.0, 60.0, 0.0]
            j[2] = 0.6 * max(0.0, -x - 300.0)               # elbow turns fast beyond 300 mm back
            return tuple(j)
        res = SR.run_job(SR.move_budget_job(ik, list(START), ik(START, None), None, RIGHT[0], RIGHT[1]))
        self.assertEqual(res["reach_mm"], 300.0)
        self.assertIn("локтя", res["why"])

    def test_no_room_means_zero(self):
        res = SR.run_job(SR.move_budget_job(lambda p, s: None, list(START), [0] * 6, None, RIGHT[0], RIGHT[1]))
        self.assertEqual((res["reach_mm"], res["budget_mm"]), (0.0, 0.0))


class ElbowSingularity(unittest.TestCase):
    """Robot 2026-11-27: moving up to the last row, "fast turn of J3" was only yellow and the
    controller stopped with 49503 -- for J1-J3 a fast turn is red."""

    def ik_turning(self, joint):
        def ik(pose, seed):
            x, y = wall_xy(pose)
            j = [0.0, 0.0, 0.0, 0.0, 60.0, 0.0]
            j[joint] += 0.6 * max(0.0, y - 200.0)       # 3 deg per 5 mm above 200 mm: between WARN and BAD
            return tuple(j)
        return ik

    def test_fast_elbow_turn_is_red(self):
        a = run(self.ik_turning(2), corner=True)
        self.assertEqual(cell(a, 0, 250), "bad")
        self.assertIn("локтя", a["why"][5][0])

    def test_same_turn_of_the_wrist_is_only_yellow(self):
        a = run(self.ik_turning(3), corner=True)
        self.assertEqual(cell(a, 0, 250), "warn")
        self.assertIn("запястье", a["why"][5][0])

    def test_reach_job_flags_the_elbow_red(self):
        plan = SR.plan_grid(START, (START[0], START[1] - 100, START[2] + 300) + START[3:], 1, 2, 100.0, 100.0)
        rep = SR.run_job(SR.reach_job(plan, self.ik_turning(2), START, [0] * 6))
        self.assertEqual(rep.worst, "bad")
        self.assertTrue(any("49503" in p.reason for p in rep.points))


class LargestRect(unittest.TestCase):
    def test_limited_by_plan_rules(self):
        r = rect(run(fake_ik()))
        self.assertLessEqual(r["span_w_mm"], SR.MAX_REGION_MM)
        self.assertLessEqual(r["span_h_mm"], SR.MAX_REGION_MM)
        self.assertLessEqual(r["frames"], SR.MAX_FRAMES)
        self.assertGreater(r["area_m2"], 0.5)

    def test_stays_out_of_red_and_unknown(self):
        a = run(fake_ik(j5_of=lambda x, y: 60.0 - 0.2 * x))
        r = rect(a)
        for row in range(r["r0"], r["r1"] + 1):
            for col in range(r["c0"], r["c1"] + 1):
                self.assertEqual(a["status"][row][col], "ok")
        self.assertLessEqual(r["dx1_mm"], 200.0)        # yellow starts at 250 mm right

    def test_warn_allowed_gives_more(self):
        # a low strip (one row of frames), so the plan limits don't cap it before the yellow column
        a = run(fake_ik(j5_of=lambda x, y: 60.0 - 0.2 * x), half_w_mm=300.0, half_h_mm=50.0)
        self.assertGreater(rect(a, allow_warn=True)["area_m2"], rect(a)["area_m2"])

    def test_small_reach_area_matches_geometry(self):
        a = run(fake_ik(reach_mm=200.0))
        r = rect(a)
        # a rectangle inside a 200 mm circle on a 50 mm grid
        self.assertLessEqual(math.hypot(max(abs(r["dx0_mm"]), abs(r["dx1_mm"])),
                                        max(abs(r["dy0_mm"]), abs(r["dy1_mm"]))), 200.0 + 1e-6)

    def test_rect_is_a_valid_plan(self):
        r = rect(run(fake_ik(j5_of=lambda x, y: 60.0 - 0.1 * y)))
        a_pose, b_pose = list(START), list(START)
        a_pose[1] -= r["dx0_mm"]; a_pose[2] += r["dy0_mm"]
        b_pose[1] -= r["dx1_mm"]; b_pose[2] += r["dy1_mm"]
        plan = SR.plan_grid(tuple(a_pose), tuple(b_pose), 1, 2, STEP_X, STEP_Y)
        self.assertEqual(plan.frames, r["frames"])

    def test_tie_prefers_centred(self):
        r = rect(run(fake_ik(), half_w_mm=1000.0, half_h_mm=1000.0))
        self.assertLessEqual(abs((r["dx0_mm"] + r["dx1_mm"]) / 2), 50.0)
        self.assertLessEqual(abs((r["dy0_mm"] + r["dy1_mm"]) / 2), 50.0)


class CornerMode(unittest.TestCase):
    """The camera is put at the BOTTOM-LEFT corner of the wanted area: only right and up."""

    def corner(self, ik):
        return run(ik, corner=True)

    def test_only_right_and_up_are_probed(self):
        seen = []

        def ik(pose, seed):
            seen.append(wall_xy(pose))
            return (0, 0, 0, 0, 60.0, 0)
        a = self.corner(ik)
        self.assertEqual((a["nx"], a["ny"]), (0, 0))
        self.assertTrue(all(x >= -1e-6 and y >= -1e-6 for x, y in seen))
        self.assertEqual(len(a["status"]), int(SR.MAX_REGION_MM / SR.AREA_CELL_MM) + 1)

    def test_rect_starts_at_the_corner(self):
        r = rect(self.corner(fake_ik()))
        self.assertEqual((r["c0"], r["r0"], r["dx0_mm"], r["dy0_mm"]), (0, 0, 0.0, 0.0))
        self.assertGreater(r["dx1_mm"], 0)
        self.assertGreater(r["dy1_mm"], 0)
        self.assertIn("кадров", r["limit_right"] + r["limit_up"])     # free arm: the plan rules stop it

    def test_singularity_to_the_right_is_the_limit(self):
        r = rect(self.corner(fake_ik(j5_of=lambda x, y: 60.0 - 0.2 * x)))
        self.assertLessEqual(r["dx1_mm"], 200.0)
        self.assertIn("J5", r["limit_right"])

    def test_out_of_reach_above(self):
        def ik(pose, seed):
            x, y = wall_xy(pose)
            return None if y > 300 else (0, 0, 0, 0, 60.0, 0)
        r = rect(self.corner(ik))
        self.assertEqual(r["dy1_mm"], 250.0)            # 300 is the margin cell next to unreachable
        self.assertIn("края досягаемости", r["limit_up"])


if __name__ == "__main__":
    unittest.main()
