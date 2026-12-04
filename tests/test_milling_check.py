"""Milling, a program as an arm route (rawshan/processes/milling/check.py) + route_check on a fake IK."""
import math
import unittest

import numpy as np

from rawshan.motion.arm_route import route_check
from rawshan.processes.milling import check as C
from rawshan.processes.milling import gcode as G
from rawshan.processes.milling import ucs as U

SQUARE = "G0 Z5\nG0 X0 Y0\nG1 Z-1 F600\nG1 X50\nY30\nX0\nY0\nG0 Z5\n"


class Route(unittest.TestCase):
    def setUp(self):
        r = U.rot(5, -3, 30)                     # a part turned 30 deg, slightly tilted
        o = np.array([500.0, -100.0, 120.0])
        self.ucs = U.from_3_points(o, o + r @ [200, 0, 0], o + r @ [30, 150, 0])

    def test_points_land_in_the_ucs(self):
        route, marks, _ = C.program_route(G.parse(SQUARE), self.ucs, zero=(10, 20, 0))
        self.assertEqual(len(route), len(marks))
        for (pose, _, label), (line, p) in zip(route, marks):
            back = U.to_ucs(self.ucs, pose[:3])
            self.assertTrue(np.allclose(back, np.add(p, (10, 20, 0)), atol=1e-6), (label, back, p))
        self.assertEqual(marks[0][0], 1)

    def test_tool_points_into_the_material(self):
        rpy = C.tool_rpy(self.ucs, current_rpy=(180, 0, 37))
        tool_z = U.rot(*rpy)[:, 2]
        self.assertAlmostEqual(float(tool_z @ U.rot(*self.ucs[3:])[:, 2]), -1.0, places=9)

    def test_turn_follows_the_flange(self):
        flat = U.from_3_points((0, 0, 0), (100, 0, 0), (0, 100, 0))
        for rz in (0, 45, -120):
            rpy = C.tool_rpy(flat, current_rpy=(180, 0, rz))
            self.assertLess(U.axis_angle_deg((0, 0, 0, *rpy), (0, 0, 0, 180, 0, rz)), 1e-6, rz)

    def test_speeds_and_thinning(self):
        route, _, step = C.program_route(G.parse(SQUARE), self.ucs)
        self.assertEqual({s for _, s, _ in route}, {C.RAPID_MM_S, 10.0})     # F600 = 10 mm/s
        circle = G.parse("G0 X10 Y0\nG2 X10 Y0 I-10 J0 F600", arc_tol_mm=0.001)
        r_full, _, _ = C.program_route(circle, self.ucs)
        r_thin, _, step = C.program_route(circle, self.ucs, max_points=20)
        self.assertLess(len(r_thin), len(r_full))
        self.assertEqual(r_thin[-1][0][:3], r_full[-1][0][:3])                # the end is kept


class FakeIk:
    """Reachable inside a ball: joints = a smooth function of the position."""
    def __init__(self, reach=900.0):
        self.reach, self.calls = reach, 0

    def __call__(self, pose, seed):
        self.calls += 1
        if math.dist(pose[:3], (0, 0, 0)) > self.reach:
            return None
        x, y, z = pose[:3]
        return (math.degrees(math.atan2(y, x)), z / 10, x / 20, 0.0, 45.0, 0.0)


def run(job):
    try:
        while True:
            next(job)
    except StopIteration as e:
        return e.value


class Check(unittest.TestCase):
    def test_reachable_program_is_green(self):
        ucs = U.from_3_points((400, 0, 100), (600, 0, 100), (400, 200, 100))
        route, marks, step = C.program_route(G.parse(SQUARE), ucs)
        rep = run(route_check(route, FakeIk(), route[0][0], (0,) * 6, step_mm=step))
        self.assertEqual(rep["worst"], "ok", rep["issues"])
        self.assertEqual(len(rep["statuses"]), len(route))

    def test_out_of_reach_is_red_with_the_line(self):
        ucs = U.from_3_points((850, 0, 100), (1050, 0, 100), (850, 200, 100))   # X50 goes beyond 900 mm
        route, marks, step = C.program_route(G.parse(SQUARE), ucs)
        rep = run(route_check(route, FakeIk(), route[0][0], (0,) * 6, step_mm=step))
        self.assertEqual(rep["worst"], "bad")
        bad = [marks[i][0] for i, (st, _) in enumerate(rep["statuses"]) if st == "bad"]
        self.assertIn(4, bad)                                                    # "G1 X50" is line 4
        self.assertIn("строка 4", rep["issues"][0][1])



class RouteCheckTinySegments(unittest.TestCase):
    """2026-12-03: CAM program with 0.01-0.1 mm segments -- IK scatter (hundredths of a degree) divided by such a
    step looked like «быстрый поворот J2/J3»; the arm drove through all of them."""

    def run_check(self, route, ik):
        from rawshan.motion.arm_route import route_check
        job = route_check(route, ik, route[0][0], [0, 0, 90, 0, 60, 0])
        try:
            while True:
                next(job)
        except StopIteration as e:
            return e.value

    def test_ik_scatter_on_tiny_segments_is_not_a_singularity(self):
        k = [0]

        def ik(pose, seed):
            k[0] += 1
            noise = 0.03 if k[0] % 2 else -0.03                  # разброс решения кинематики
            return [pose[0] * 0.1, 10 + noise, 90 - noise, 0, 60, pose[1] * 0.05]
        route = [((300 + 0.02 * i, 0, 100, 180, 0, 0), 20.0, f"строка {i}") for i in range(200)]
        rep = self.run_check(route, ik)
        self.assertEqual(rep["worst"], "ok", rep["issues"][:3])

    def test_real_swing_is_still_red(self):
        def ik(pose, seed):                                      # J3 разворачивается на 20° за 5 мм -- настоящее
            return [0, 10, 90 + 4.0 * (pose[0] - 300), 0, 60, 0]
        route = [((300 + 5 * i, 0, 100, 180, 0, 0), 20.0, f"строка {i}") for i in range(1, 4)]
        rep = self.run_check(route, ik)
        self.assertEqual(rep["worst"], "bad")
        self.assertIn("J3", rep["issues"][0][1])


class RouteThinning(unittest.TestCase):
    """2026-12-04: программа из CAM -- тысячи G1 по 2 точки; проверка прореживает по всей программе."""

    def test_cam_lines_are_thinned_across_moves(self):
        lines = ["G21 G90", "G0 X0 Y0 Z0", "G1 X0.1 F600"] + [f"X{0.1 * i:.1f}" for i in range(2, 3001)] + ["M30"]
        prog = G.parse("\n".join(lines) + "\n")                      # 3000 ходов по 0,1 мм = 300 мм
        route, marks, step = C.program_route(prog, (0, 0, 0, 0, 0, 0), (0, 0, 0), (180, 0, 0), max_points=100)
        self.assertLess(len(route), 110)
        self.assertAlmostEqual(route[-1][0][0], 300.0, places=3)          # конец программы -- всегда
        old, _, _ = C.program_route(prog, (0, 0, 0, 0, 0, 0), (0, 0, 0), (180, 0, 0), max_points=100,
                                    across_moves=False)
        self.assertGreaterEqual(len(old), 3000)                            # поточечный запуск -- все углы

    def test_speed_change_is_kept(self):
        prog = G.parse("G21 G90\nG0 X0 Y0 Z5\nG0 X0.2\nG1 Z0 F600\nG1 X0.3\nG1 X100\nM30\n")
        route, _, _ = C.program_route(prog, (0, 0, 0, 0, 0, 0), (0, 0, 0), (180, 0, 0), max_points=5)
        speeds = [sp for _p, sp, _l in route]
        self.assertIn(C.RAPID_MM_S, speeds)
        self.assertIn(10.0, speeds)

if __name__ == "__main__":
    unittest.main()


class Run(unittest.TestCase):
    PROG = "G21 G90\nG0 Z5\nM3 S10000\nG0 X10 Y0\nG1 Z-1 F600\nG1 X40\nG0 Z5\nM0\nG0 X0\nM30\n"

    def setUp(self):
        self.ucs = (100.0, 50.0, 20.0, 0.0, 0.0, 0.0)
        self.prog = G.parse(self.PROG)
        self.rpy = (180.0, 0.0, 0.0)

    def test_approach_goes_up_then_over_then_down(self):
        route, lines, pauses = C.run_route(self.prog, self.ucs, (0, 0, 0), self.rpy, (0, 0, 0), (300, 50, 25))
        a, b = route[0][0], route[1][0]
        self.assertAlmostEqual(a[0], 300); self.assertAlmostEqual(a[2], 30)   # straight up to the safe Z (5+5 above UCS)
        self.assertAlmostEqual(b[0], 100); self.assertAlmostEqual(b[2], 30)   # over the first point (G0 Z5 at X0 Y0)
        self.assertEqual(lines[:2], [0, 0])
        self.assertTrue(all(v <= C.RUN_RAPID_MM_S for _, v, _ in route))
        self.assertEqual(sorted(pauses.values())[0].split(":")[0] in ("строка 3", "строка 8"), True)
        self.assertEqual(len(pauses), 2)                                        # M3 and M0

    def test_air_run_is_lifted_and_has_no_spindle_prompt(self):
        route, _, pauses = C.run_route(self.prog, self.ucs, (0, 0, 0), self.rpy, (0, 0, 0), (110, 50, 25), lift_mm=10)
        self.assertAlmostEqual(min(p[2] for p, _, _ in route), 20 - 1 + 10)
        self.assertEqual(len(pauses), 1)
        self.assertIn("M0", list(pauses.values())[0])

    def test_spindle_prompt_also_without_s_on_the_line(self):
        # S a line before M3, or no S at all: still "switch the spindle on" (it was skipped as 0 rpm, like M5)
        for text, rpm in (("S12000\nM3\n" + SQUARE + "M5\nM30", "12000 об/мин"),
                          ("M3\n" + SQUARE + "M5\nM30", "не заданы")):
            prog = G.parse(text)
            _, _, pauses = C.run_route(prog, self.ucs, (0, 0, 0), self.rpy, (0, 0, 0), (110, 50, 25))
            self.assertEqual(len(pauses), 1, text)                              # M3 asks, M5 does not
            self.assertIn("включите шпиндель", list(pauses.values())[0])
            self.assertIn(rpm, list(pauses.values())[0])

    def test_flange_pose_accounts_for_the_tcp(self):
        tip = (100.0, 0.0, 50.0, 180.0, 0.0, 0.0)                 # tool pointing down
        f = C.flange_pose(tip, (0, 0, 40))
        self.assertAlmostEqual(f[2], 90.0)                          # flange 40 mm above the tip
