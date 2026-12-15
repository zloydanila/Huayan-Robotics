"""Фрезеровка: G-code -> очередь MoveL / MoveC (rawshan/processes/milling/stream.py)."""
import math
import unittest

import numpy as np

from rawshan.processes.milling import gcode as G
from rawshan.processes.milling import stream as S

UCS = (100.0, 50.0, 20.0, 0.0, 0.0, 0.0)
RPY = (180.0, 0.0, 0.0)            # tool down: flange = tip + TCP along +Z of the base


def build(text, tcp=(0, 0, 0), lift=0.0, here=(100.0, 50.0, 60.0), zero=(0, 0, 0)):
    return S.build(G.parse(text), UCS, zero, RPY, tcp, here, lift)


class Build(unittest.TestCase):
    def test_entry_clearance_matches_check_queue_and_servo_on_grid(self):
        from rawshan.processes.milling import check, servo
        from rawshan.processes.milling.surface import Grid
        grid = Grid([0, 15, 30], [0, 10, 20], np.array([[0, .3, 0], [.3, 0, .3], [0, .3, 0]]))
        here = (130., 65., 20.)
        for first in ("G0 X25 Y20\nG0 Z6", "G0 X0 Y0 Z0\nG0 X25 Y20 Z6", "G0 X25 Y20 Z0"):
            with self.subTest(first=first):
                p = G.parse(first + "\nG1 Z-1 F120")
                route, _, _ = check.checked_route(p, UCS, [0]*3, RPY, here, zcorr=grid)
                cmds, pauses = S.build(p, UCS, [0]*3, RPY, [0]*3, here, zcorr=grid)
                blocks = servo.chunks(cmds, pauses, (*here, *RPY), 500)
                for pts in ([r[0] for r in route], [c["to"] for c in cmds],
                            np.vstack([b["poses"] for b in blocks])):
                    xyz = np.asarray([here, *(q[:3] for q in pts)])
                    lateral = np.linalg.norm(np.diff(xyz[:, :2], axis=0), axis=1) > 1e-6
                    self.assertTrue(lateral.any())
                    self.assertGreaterEqual(xyz[1:, 2][lateral].min(), 25.)
                    np.testing.assert_allclose(xyz[-1, :2], [125., 70.])

    def test_rapid_cannot_plunge_or_traverse_on_the_surface(self):
        from rawshan.processes.milling import check
        for text, line, z in (("G0 X10 Y10 Z-1", 1, 0), ("G0 X5\nG0 Y25\nG1 Z-2 F100", 2, 0),
                              ("G0 Z6\nG1 Z-2 F120\nG0 X25 Z6", 3, 0), ("G0 Z1\nG0 X20", 1, -2)):
            with self.subTest(text=text):
                p = G.parse(text)
                args = (p, UCS, (0, 0, z), RPY)
                with self.assertRaisesRegex(RuntimeError, f"Строка {line}"):
                    check.checked_route(*args, (130, 50, 20))
                with self.assertRaisesRegex(RuntimeError, f"Строка {line}"):
                    S.build(*args, [0]*3, (130, 50, 20))

    def test_resume_on_retract_does_not_reenter_the_cut(self):
        p = G.parse("G0 Z6\nG1 Z-2 F120\nG1 X25\nG0 Z6\nG0 X35")
        cmds, _ = S.build(p, UCS, [0]*3, RPY, [0]*3, (150, 70, 30), from_line=4)
        self.assertGreaterEqual(min(c["to"][2] for c in cmds), 26)
        self.assertEqual(cmds[-1]["to"][:3], (135, 50, 26))

    def test_lines_and_approach(self):
        cmds, pauses = build("G21 G90\nG0 Z5\nG0 X10 Y0\nG1 Z-1 F600\nG1 X40\nG0 Z5\nM30\n",
                             here=(130.0, 50.0, 60.0))                       # to the side, above the safe height
        self.assertEqual([c["kind"] for c in cmds], ["L"] * 7)              # врезание Z5 -> Z-1 -- из двух
        plunge = [c for c in cmds if c["line"] == 4]
        self.assertEqual(len(plunge), 2)
        self.assertTrue(plunge[0]["fast"] and plunge[0]["speed"] > 10.0)     # воздух -- на холостом ходу
        self.assertAlmostEqual(plunge[0]["prog"][2], S.FAST_APPROACH_MM)       # до 1 мм над поверхностью
        self.assertAlmostEqual(plunge[1]["speed"], 10.0)                     # дальше -- F600
        self.assertEqual([c["line"] for c in cmds[:3]], [0, 2, 3])          # above, then direct to G0 Z5
        self.assertAlmostEqual(cmds[0]["to"][2], 60.0)                       # over the first point at Z60
        self.assertAlmostEqual(cmds[0]["to"][0], 100.0)
        self.assertAlmostEqual(cmds[1]["to"][2], 25.0)                       # never dive to the implicit Z0
        low, _ = build("G21 G90\nG0 Z5\nG1 X10 F600\nM30\n", here=(150.0, 50.0, 22.0))
        self.assertEqual([c["line"] for c in low[:3]], [0, 0, 2])            # up, over, down
        self.assertAlmostEqual(low[0]["to"][2], 30.0)                        # top Z5 + 5 above the part
        cut = [c for c in cmds if c["line"] == 5][0]
        self.assertAlmostEqual(cut["speed"], 10.0)                           # F600 = 10 mm/s
        self.assertEqual(cmds[-1]["radius"], 0.0)                            # the last one stops
        self.assertEqual(cmds[0]["radius"], 0)
        self.assertTrue(all(0 < c["radius"] <= S.BLEND_MM for c in cmds[1:-1]))
        self.assertEqual(pauses, {})

    def test_fast_approach_respects_zero_z_and_air_run(self):
        # Ноль Z на 2 мм ниже поверхности: материал начинается на Z+2 программы -- быстро только до Z+3.
        cmds, _ = build("G21 G90\nG0 X10 Y0 Z5\nG1 Z-1 F120\nM30\n", zero=(0, 0, -2.0))
        fast = [c for c in cmds if c.get("fast")]
        self.assertEqual(len(fast), 1)
        self.assertAlmostEqual(fast[0]["prog"][2], 3.0)
        air, _ = build("G21 G90\nG0 X10 Y0 Z5\nG1 Z-1 F120\nM30\n", lift=10)
        fast = [c for c in air if c.get("fast")]
        self.assertAlmostEqual(fast[0]["prog"][2], S.FAST_APPROACH_MM)       # в воздухе -- как при резке
        low, _ = build("G21 G90\nG0 X10 Y0 Z0.5\nG1 Z-1 F120\nM30\n")
        self.assertFalse([c for c in low if c.get("fast")])                 # начало ниже 1 мм -- вся на подаче

    def test_air_run_must_clear_the_surface(self):
        with self.assertRaisesRegex(RuntimeError, "задевает"):
            build("G0 Z5\nG1 Z-12 F300", lift=10)

    def test_first_combined_rapid_never_dives_to_implicit_zero(self):
        cmds, _ = build("G0 X10 Y20 Z5\nG1 Z-1 F300", here=(150, 50, 20))
        self.assertEqual([c["approach"] for c in cmds[:3]], ["отход", "переход", "над первым G0"])
        self.assertTrue(all(c["to"][2] == 30 for c in cmds[:3]))
        self.assertEqual(cmds[2]["to"][:2], cmds[3]["to"][:2])
        self.assertEqual(cmds[3]["to"][2], 25)

    def test_same_speed_does_not_merge_cut_into_rapid(self):
        cmds, _ = build("G0 X10 Z0\nG1 X20 F1800")
        self.assertEqual([c["line"] for c in cmds if c["line"]], [1, 2])

    def test_multiple_prompts_before_one_move(self):
        cmds, pauses = build("G0 Z5\nM5\nT2 M6\nM3 S7000\nG1 X20 F600")
        text = pauses[len(cmds) - 1]
        for word in ("выключите", "смените", "включите"):
            self.assertIn(word, text)

    def test_arc_is_one_movec_on_the_arc(self):
        cmds, _ = build("G21 G90\nG0 X0 Y0 Z0\nG1 X10 F600\nG3 X30 Y0 I10 J0\nG1 X40\nM30\n")
        arcs = [c for c in cmds if c["kind"] == "C"]
        self.assertEqual(len(arcs), 2)                                       # 180° > 170° -> two pieces
        self.assertAlmostEqual(sum(a["length"] for a in arcs), math.pi * 10, delta=0.05)
        for a in arcs:
            for q in (a["via"], a["to"]):                                   # on the circle centre (20, 0), R10
                self.assertAlmostEqual(math.hypot(q[0] - 120.0, q[1] - 50.0), 10.0, delta=0.01)
        self.assertAlmostEqual(arcs[-1]["to"][0], 130.0, delta=1e-6)
        one, _ = build("G21 G90\nG0 X0 Y0 Z0\nG1 X10 F600\nG3 X20 Y10 I0 J10\nM30\n")
        self.assertEqual(sum(c["kind"] == "C" for c in one), 1)             # 90° -> one MoveC

    def test_full_circle_is_split(self):
        cmds, _ = build("G21 G90\nG0 X0 Y0 Z0\nG1 X10 F600\nG2 X10 Y0 I10 J0\nM30\n")
        arcs = [c for c in cmds if c["kind"] == "C"]
        self.assertGreaterEqual(len(arcs), 3)                                # 360° -> pieces <= 170°
        self.assertAlmostEqual(sum(a["length"] for a in arcs), 2 * math.pi * 10, delta=0.1)
        self.assertAlmostEqual(arcs[-1]["to"][0], 110.0, delta=1e-6)         # back to the start

    def test_helix_is_lines(self):
        cmds, _ = build("G21 G90\nG0 X0 Y0 Z0\nG1 X10 F600\nG2 X10 Y0 Z-2 I10 J0\nM30\n")
        self.assertFalse(any(c["kind"] == "C" for c in cmds))
        hel = [c for c in cmds if c["line"] == 4]
        self.assertGreater(len(hel), 30)                                     # ~63 mm at ~1 mm
        self.assertAlmostEqual(hel[-1]["to"][2], 18.0, delta=1e-6)

    def test_g4_waits_before_the_next_move(self):
        cmds, _ = build("G21 G90\nG0 X0 Y0 Z0\nG1 X10 F600\nG4 P1.5\nG1 X20\nM30\n")
        dwell = [c for c in cmds if c.get("dwell_s")]
        self.assertEqual(len(dwell), 1)
        self.assertAlmostEqual(dwell[0]["dwell_s"], 1.5)
        self.assertEqual(dwell[0]["line"], 5)                            # the move after G4, not before it

    def test_g4_sum_of_two_dwells_on_one_line(self):
        cmds, _ = build("G21 G90\nG0 X0 Y0 Z0\nG4 P0.5\nG4 P0.25\nG1 X10 F600\nM30\n")
        dwell = [c for c in cmds if c.get("dwell_s")]
        self.assertEqual(len(dwell), 1)
        self.assertAlmostEqual(dwell[0]["dwell_s"], 0.75)

    def test_m3_on_the_same_line_pauses_before_that_move(self):
        cmds, pauses = build("G21 G90\nG0 X0 Y0 Z0\nG1 X10 F600 M3 S9000\nM30\n")
        self.assertEqual(len(pauses), 1)
        k = next(iter(pauses))
        self.assertEqual(cmds[k]["line"], 3)                             # the cut itself, not the next one
        self.assertEqual(cmds[k - 1]["radius"], 0.0)                     # stops before the spindle prompt

    def test_m6_tool_change_pauses_before_the_next_move(self):
        cmds, pauses = build("G21 G90\nG0 X0 Y0 Z0\nM6 T2\nG1 X10 F600\nM30\n")
        self.assertEqual(len(pauses), 1)
        k = next(iter(pauses))
        self.assertEqual(cmds[k]["line"], 4)
        self.assertIn("смените инструмент на T2", pauses[k])

    def test_m5_stops_the_spindle_before_the_next_move(self):
        cmds, pauses = build("G21 G90\nG0 X0 Y0 Z0\nM3 S9000\nG1 X10 F600\nM5\nG0 Z5\nM30\n")
        self.assertIn("выключите шпиндель", " ".join(pauses.values()))
        k = next(i for i, text in pauses.items() if "выключите" in text)
        self.assertEqual(cmds[k]["line"], 6)                             # before the G0 that follows M5

    def test_m5_at_the_end_needs_no_pause(self):
        _cmds, pauses = build("G21 G90\nG0 X0 Y0 Z0\nM3 S9000\nG1 X10 F600\nM5\nM30\n")
        self.assertNotIn("выключите", " ".join(pauses.values()))

    def test_pause_before_spindle_has_radius_zero(self):
        cmds, pauses = build("G21 G90\nG0 Z5\nM3 S12000\nG0 X10\nG1 Z-1 F600\nG1 X20\nM30\n")
        self.assertEqual(len(pauses), 1)
        k = list(pauses)[0]
        self.assertIn("шпиндель", pauses[k])
        self.assertEqual(cmds[k - 1]["radius"], 0.0)                         # stops before the pause
        _, lifted = build("G21 G90\nG0 Z5\nM3 S12000\nG0 X10\nM30\n", lift=10)
        self.assertEqual(lifted, {})                                         # air run: no spindle prompt

    def test_tcp_and_lift(self):
        cmds, _ = build("G21 G90\nG0 X0 Y0 Z0\nG1 X10 F600\nM30\n", tcp=(0, 0, 40), lift=5)
        last = cmds[-1]["to"]
        self.assertAlmostEqual(last[2], 20 + 5 + 40)                         # tip at UCS Z+5, flange 40 above
        self.assertAlmostEqual(last[0], 110.0)



class SurfaceCorrection(unittest.TestCase):
    def setUp(self):
        from rawshan.processes.milling.twist import Twist
        self.twist = Twist((300, 0, 0), (0, 200, 0), (300, 200, 4))
        self.base = (0, 0, 0, 0, 0, 0)

    def cut(self, moves, zero=(0, 0, 0), lift=0, **kw):
        prog = G.parse("G0 Z6\n" + moves)
        self.assertTrue(prog.ok, prog.errors)
        cmds, _ = S.build(prog, self.base, zero, RPY, (0, 0, 0), (300, 200, 4),
                          lift, zcorr=self.twist, **kw)
        return [c for c in cmds if c["line"] and not c.get("rapid")]

    def assert_depth(self, cuts, expected=-1):
        self.assertGreater(len(cuts), 2)
        for a, b in zip(cuts, cuts[1:]):
            for x, y, z in np.linspace(a["to"][:3], b["to"][:3], 21):
                self.assertAlmostEqual(z - self.twist(x, y), expected, delta=0.041)

    def test_long_diagonals_both_signs(self):
        for start, end in (("X0 Y0", "X300 Y200"), ("X0 Y200", "X300 Y0")):
            with self.subTest(start=start):
                self.assert_depth(self.cut(f"G0 {start}\nG1 Z-1 F600\nG1 {end}"))

    def test_cam_microsegments_merge_in_corrected_space(self):
        moves = "G1 Z-1 F600\n" + "\n".join(f"X{3*i} Y{2*i}" for i in range(1, 101))
        cuts = self.cut(moves, merge_tol=0.2)
        self.assert_depth(cuts)
        self.assertLess(len(cuts), 101)

    def test_off_grid_and_shifted_zero(self):
        self.assert_depth(self.cut("G1 Z-1 F600\nG1 X600 Y400", zero=(-150, -100, 0), lift=10), 9)

    def test_warped_arc_uses_chords_and_flat_arc_stays_native(self):
        moves = "G0 X200 Y100\nG1 Z-1 F600\nG3 X100 Y100 I-50 J0"
        cuts = self.cut(moves)
        self.assertTrue(all(c["kind"] == "L" for c in cuts))
        self.assert_depth(cuts)
        self.twist = None
        self.assertEqual(self.cut(moves)[-1]["kind"], "C")

    def test_ik_includes_compensated_diagonal(self):
        from rawshan.processes.milling.check import program_route
        prog = G.parse("G0 Z6\nG1 Z-1 F600\nG1 X300 Y200")
        route, marks, _ = program_route(prog, self.base, zcorr=self.twist, max_points=2)
        self.assertTrue(any(np.allclose(p[:3], [150, 100, 0]) for p, _, _ in route))
        self.assertIn((3, (150, 100, -1)), marks)

    def test_axis_parallel_move_is_not_fragmented(self):
        cuts = self.cut("G0 Y100\nG1 Z-1 F600\nG1 X300")
        self.assertEqual(len(cuts), 2)
        self.assertEqual(cuts[-1]["to"][:3], (300, 100, 1))


class Merge(unittest.TestCase):
    """Почти прямые G1 -> одна MoveL (CAM-рельеф: тысячи отрезков по долям миллиметра)."""

    def prog(self, pts, feed=600):
        lines = ["G21 G90", "G0 X0 Y0 Z0", f"G1 X{pts[0][0]:.4f} Y{pts[0][1]:.4f} F{feed}"]
        lines += [f"X{x:.4f} Y{y:.4f}" for x, y in pts[1:]]
        return "\n".join(lines + ["M30"]) + "\n"

    def cut(self, cmds):
        return [c for c in cmds if c["line"] > 0]

    def test_noisy_line_is_one_move(self):
        rng = np.random.default_rng(1)
        pts = [(0.5 * i, rng.uniform(-0.005, 0.005)) for i in range(1, 101)]      # 50 мм, шум 5 мкм
        cmds, _ = build(self.prog(pts))
        cut = self.cut(cmds)
        self.assertEqual(len(cut), 1)
        self.assertAlmostEqual(cut[0]["length"], 50.0, delta=0.01)
        raw, _ = S.build(G.parse(self.prog(pts)), UCS, (0, 0, 0), RPY, (0, 0, 0), (100.0, 50.0, 60.0), 0.0,
                         merge_tol=0)
        self.assertEqual(len(self.cut(raw)), 100)                                 # без слияния -- как было

    def test_corner_and_reversal_are_kept(self):
        cmds, _ = build(self.prog([(10, 0), (20, 0), (20, 10), (20, 20)]))
        self.assertEqual(len(self.cut(cmds)), 2)                                   # угол 90°: два хода
        cmds, _ = build(self.prog([(10, 0), (20, 0), (5, 0)]))
        self.assertEqual(len(self.cut(cmds)), 2)                                   # туда и обратно -- не сливать

    def test_not_through_spindle_or_feed_change(self):
        text = "G21 G90\nG0 X0 Y0 Z0\nG1 X10 F600\nM3 S10000\nG1 X20\nG1 X30 F1200\nM30\n"
        cmds, pauses = build(text)
        self.assertEqual(len(self.cut(cmds)), 3)
        self.assertEqual(len(pauses), 1)

    def test_spindle_without_s_still_pauses(self):
        cmds, pauses = build("G21 G90\nG0 X0 Y0 Z0\nM3\nG1 X10 F600\nM5\nG1 X20\nM30\n")
        self.assertEqual(len(pauses), 2)                     # M3: turn on (rpm unknown), M5: turn off
        self.assertIn("не заданы", next(t for t in pauses.values() if "включите" in t))

    def test_from_line_after_m3_without_s(self):
        text = "G21 G90\nG0 Z5\nM3\nG0 X10 Y0\nG1 Z-1 F600\nG1 X40\nG1 Y20\nG0 Z5\nM5\nM30\n"
        cmds, pauses = S.build(G.parse(text), UCS, (0, 0, 0), RPY, (0, 0, 0), (130.0, 50.0, 60.0),
                               from_line=7, spindle_on=0.0)
        pre = [c for c in cmds if not c["line"]]
        self.assertIn("включите шпиндель", pauses[len(pre) - 1])

    def test_from_line(self):
        text = "G21 G90\nG0 Z5\nM3 S9000\nG0 X10 Y0\nG1 Z-1 F600\nG1 X40\nG1 Y20\nG0 Z5\nM5\nM30\n"
        full, _ = build(text, here=(130.0, 50.0, 60.0))
        cmds, pauses = S.build(G.parse(text), UCS, (0, 0, 0), RPY, (0, 0, 0), (130.0, 50.0, 60.0),
                               from_line=7, spindle_on=9000)
        prog = [c for c in cmds if c["line"]]
        self.assertEqual(prog[0]["line"], 7)                                 # строки 1..6 пропущены
        pre = [c for c in cmds if not c["line"]]
        self.assertAlmostEqual(pre[-1]["to"][0], 140.0)                      # спуск к началу строки 7: X40 Y0 Z-1
        self.assertAlmostEqual(pre[-1]["to"][2], 19.0)
        self.assertAlmostEqual(pre[-1]["speed"], 10.0)                       # спуск на подаче, не холостым
        self.assertAlmostEqual(max(c["to"][2] for c in pre), max(c["to"][2] for c in full[:3]))  # высота -- по всей программе
        self.assertIn(len(pre) - 1, pauses)                                  # перед спуском -- шпиндель
        self.assertIn("включите шпиндель", pauses[len(pre) - 1])
        air, apauses = S.build(G.parse(text), UCS, (0, 0, 0), RPY, (0, 0, 0), (130.0, 50.0, 60.0), 10.0,
                               from_line=7, spindle_on=9000)
        self.assertEqual(apauses, {})                                        # в воздухе шпиндель не просит

    def test_blend_parameter(self):
        cmds, _ = S.build(G.parse(self.prog([(50, 0), (50, 50)])), UCS, (0, 0, 0), RPY, (0, 0, 0),
                          (100.0, 50.0, 60.0), 0.0, blend=1.5)
        self.assertEqual(self.cut(cmds)[0]["radius"], 1.5)

if __name__ == "__main__":
    unittest.main()
