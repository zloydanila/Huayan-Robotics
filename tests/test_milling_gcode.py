"""Milling, G-code reader (rawshan/processes/milling/gcode.py): moves, arcs, modes, units, problems."""
import math
import os
import unittest

from rawshan.processes.milling import gcode as G

SAMPLES = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "experiments", "milling", "samples")


def ends(prog):
    return [tuple(round(c, 3) for c in m.pts[-1]) for m in prog.moves]


def max_radius_error(pts, centre, r):
    return max(abs(math.hypot(p[0] - centre[0], p[1] - centre[1]) - r) for p in pts)


class Lines(unittest.TestCase):
    def test_leading_xy_uses_first_absolute_rapid_height_only(self):
        p = G.parse("G0 X10\nY4\nZ6\nG1 Z-1 F120")
        self.assertEqual(ends(p), [(10, 0, 6), (10, 4, 6), (10, 4, 6), (10, 4, -1)])
        self.assertTrue(p.warnings)
        for a, b in zip(p.moves, p.moves[1:]):
            self.assertEqual(a.pts[-1], b.pts[0])
        for text in ("G0 X10 Z0\nG0 Z6", "G0 X10\nG91 G0 Z6", "G0 X10\nG1 Z6 F200"):
            self.assertEqual(ends(G.parse(text))[0], (10, 0, 0))

    def test_square(self):
        p = G.parse("G21 G90\nG0 Z5\nG0 X0 Y0\nG1 Z-1 F300\nG1 X50 F600\nY40\nX0\nY0\nG0 Z5\nM30")
        self.assertTrue(p.ok, p.errors)
        self.assertEqual([m.kind for m in p.moves], ["rapid", "rapid", "cut", "cut", "cut", "cut", "cut", "rapid"])
        self.assertEqual(ends(p)[3:7], [(50, 0, -1), (50, 40, -1), (0, 40, -1), (0, 0, -1)])
        self.assertEqual(p.moves[3].feed, 600)
        st = p.stats()
        self.assertAlmostEqual(st["cut_mm"], 6 + 2 * 50 + 2 * 40)      # the plunge Z5 -> Z-1 is a cut too
        self.assertEqual(p.bounds("cut"), ((0, 0, -1), (50, 40, 5)))
        self.assertEqual(p.events[-1].kind, "end")

    def test_relative_inches_compact_comments(self):
        p = G.parse("N10 g20 g91 (inch, incremental)\nN20 g1x1y2f10 ; comment\nN30 G0 X-1")
        self.assertTrue(p.ok, p.errors)
        self.assertEqual(ends(p), [(25.4, 50.8, 0), (0, 50.8, 0)])
        self.assertAlmostEqual(p.moves[0].feed, 254.0)

    def test_modal_motion_and_feed(self):
        p = G.parse("G1 X10 F500\nX20\nY5\nG0 Z3\nX0")
        self.assertEqual([m.kind for m in p.moves], ["cut", "cut", "cut", "rapid", "rapid"])
        self.assertTrue(all(m.feed == 500 for m in p.moves if m.kind == "cut"))


class Arcs(unittest.TestCase):
    def test_full_circle_ij(self):
        p = G.parse("G0 X10 Y0\nG1 Z0 F100\nG2 X10 Y0 I-10 J0 F600", arc_tol_mm=0.01)
        self.assertTrue(p.ok, p.errors)
        arc = p.moves[-1]
        self.assertTrue(arc.arc)
        self.assertLess(max_radius_error(arc.pts, (0, 0), 10), 1e-9)
        self.assertAlmostEqual(G._length(arc.pts), 2 * math.pi * 10, delta=0.05)
        # CW from (10,0): the next point goes down (negative y)
        self.assertLess(arc.pts[1][1], 0)

    def test_ccw_quarter_and_chord_tolerance(self):
        p = G.parse("G0 X10 Y0\nG3 X0 Y10 I-10 J0 F600", arc_tol_mm=0.01)
        arc = p.moves[-1]
        self.assertGreater(arc.pts[1][1], 0)                     # CCW from (10,0): up
        self.assertAlmostEqual(G._length(arc.pts), math.pi * 10 / 2, delta=0.02)
        # chord error: midpoint of each segment is within tolerance of the circle
        for a, b in zip(arc.pts, arc.pts[1:]):
            mid = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
            self.assertLess(10 - math.hypot(*mid), 0.0101)

    def test_r_short_and_long(self):
        p = G.parse("G0 X0 Y0\nG2 X20 Y0 R10 F600\nG0 X0 Y0\nG2 X10 Y10 R-10")
        self.assertTrue(p.ok, p.errors)
        half = p.moves[1]
        self.assertAlmostEqual(G._length(half.pts), math.pi * 10, delta=0.05)
        self.assertGreater(max(pt[1] for pt in half.pts), 9.9)    # CW from (0,0) to (20,0): over the top
        long_ = p.moves[3]
        self.assertAlmostEqual(G._length(long_.pts), 1.5 * math.pi * 10, delta=0.1)

    def test_helix(self):
        p = G.parse("G0 X5 Y0 Z0\nG2 X5 Y0 Z-2 I-5 J0 F300")
        arc = p.moves[-1]
        self.assertAlmostEqual(arc.pts[-1][2], -2)
        self.assertAlmostEqual(arc.pts[len(arc.pts) // 2][2], -1, delta=0.1)

    def test_g18_plane(self):
        p = G.parse("G18\nG0 X10 Z0\nG2 X0 Z10 I-10 K0 F600")
        self.assertTrue(p.ok, p.errors)
        arc = p.moves[-1]
        self.assertLess(max(abs(math.hypot(q[0], q[2]) - 10) for q in arc.pts), 1e-9)
        self.assertTrue(all(abs(q[1]) < 1e-12 for q in arc.pts))

    def test_bad_centre(self):
        p = G.parse("G0 X10 Y0\nG2 X0 Y12 I-10 J0 F600")
        self.assertFalse(p.ok)
        self.assertIn("радиус", p.errors[0][1])


class Problems(unittest.TestCase):
    def test_ambiguous_modal_commands_and_numeric_overflow(self):
        for text in ("G91 G90 G1 X5 F20", "G0 G1 X2 F10", "G1 X1 F2 F32",
                     "M3.9 S1000", "M3 M5", "T1.2", "S-10", "G95\nG1 X2 F120",
                     "G1 X1 F120\nG80\nX5", "G2 X2 I1 R1 F100", "G90.1 G2 X2 I1 F100",
                     "G20 G1 X" + "9"*308 + " F600", "G1 X1e-3 F100", "G1 X1 U20 F100",
                     "G1 X1 R1 F100", "G17 G2 X2 I1 K4 F100", "G2 X.01 R0 F100"):
            with self.subTest(text=text):
                self.assertFalse(G.parse(text).ok)
        self.assertTrue(G.parse("G1 X1 F120\nG80\nG0 X5").ok)

    def test_errors(self):
        p = G.parse("G1 X10\nG0 X0 A30\nG81 X1 Y1 Z-3 R1\nG41 X5\nG28\nG55")
        texts = " | ".join(t for _, t in p.errors)
        for bit in ("без подачи F", "ось A", "цикл", "G41", "G28", "G55"):
            self.assertIn(bit, texts)
        self.assertEqual([ln for ln, _ in p.errors], [1, 2, 3, 4, 5, 6])

    def test_bad_motion_does_not_fall_back_to_modal_g0(self):
        for line in ("G92 Z0", "G52 X1", "G0.01 X2", "G4 P-1", "G4 P1 X2", "X1 X2", "Z--3", "X#1"):
            with self.subTest(line=line):
                program = G.parse("G0 Z5\n" + line)
                self.assertFalse(program.ok)
                self.assertEqual(len(program.moves), 1)

    def test_harmless_and_unknown(self):
        p = G.parse("G54 G40 G49 G80 G94 G64 G43 H1\nT1 M6\nM8\nG0 X1\nM9\nM5\nG12\nM99\nG0 X2\nM30\nG0 X99")
        self.assertTrue(p.ok, p.errors)
        w = " | ".join(t for _, t in p.warnings)
        self.assertIn("G12", w)
        self.assertIn("M99", w)
        self.assertIn("после M2/M30", w)
        self.assertEqual(ends(p), [(1, 0, 0), (2, 0, 0)])
        self.assertEqual([e.kind for e in p.events], ["tool", "coolant", "coolant", "spindle", "end"])

    def test_spindle_speed_and_tool_are_modal(self):
        # S and T stay set: "S12000" a line before "M3" must still ask to switch the spindle on
        # (an M3 event with speed 0 was silently skipped by the run's spindle prompt)
        p = G.parse("T2\nS12000\nM6\nM3\nG0 X1\nM5\nM4\nS8000 M3\nM30")
        ev = [(e.kind, e.value) for e in p.events]
        self.assertEqual(ev, [("tool", 2), ("spindle", 12000.0), ("spindle", 0.0), ("spindle", -12000.0),
                              ("spindle", 8000.0), ("end", 30)])
        self.assertFalse(any("без оборотов" in t for _, t in p.warnings))

    def test_spindle_without_any_speed_is_warned(self):
        p = G.parse("M3\nG0 X1\nM30")
        self.assertTrue(p.ok)
        self.assertTrue(any("без оборотов S" in t for _, t in p.warnings), p.warnings)

    def test_dwell_counts_in_time(self):
        p = G.parse("G1 X60 F600\nG4 P2.5")
        self.assertAlmostEqual(p.stats()["time_s"], 6 + 2.5)


class Samples(unittest.TestCase):
    def test_samples_parse_clean(self):
        for name in ("square_circle.nc", "pocket.nc"):
            with open(os.path.join(SAMPLES, name), encoding="utf-8") as f:
                p = G.parse(f.read())
            self.assertTrue(p.ok, (name, p.errors))
            self.assertEqual(p.warnings, [], name)
            lo, hi = p.bounds("cut")
            self.assertGreaterEqual(lo[0], 0, name)
            d = G.preview_data(p)
            self.assertEqual(len(d["paths"]), len(p.moves))

    def test_preview_thinning(self):
        text = "G1 F600\n" + "\n".join(f"X{i * 0.1:.1f} Y{(i % 2) * 0.1:.1f}" for i in range(5000))
        d = G.preview_data(G.parse(text), max_points=2000)
        self.assertLessEqual(sum(len(p["pts"]) for p in d["paths"]), 10001)
        self.assertGreater(d["thinned"], 1)


if __name__ == "__main__":
    unittest.main()
