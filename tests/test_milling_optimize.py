"""Engraving strokes may move as a unit, never change feeds, depths or direction."""
import json
import math
import random
import unittest
from collections import Counter
from pathlib import Path
from unittest.mock import patch

from rawshan.processes.milling import gcode
from rawshan.processes.milling.optimize import optimize

A4 = Path(__file__).resolve().parents[1] / "Gerb_A4" / "Gerb_A4_V30.nc"
HEAD = "(RAWShan)\nG21 G17 G90 G94\nG0 Z5.000\nM3\n"
TAIL = "M5\nM30"


def stroke(x, end):
    return f"G0 X{x} Y0\nG1 Z-0.190 F100\nG1 X{end} Y0 Z-0.330 F420\nG0 Z5.000\n"


def file_for(*xs):
    return HEAD + "".join(stroke(x, x + 1) for x in xs) + TAIL


class Optimize(unittest.TestCase):
    @unittest.skipUnless(A4.is_file(), "Нет файла герба A4")
    def test_gerb_a4_preserves_all_cut_edges_depths_feeds_bounds_and_events(self):
        src = A4.read_text(encoding="utf-8")
        out, info = optimize(src)
        self.assertEqual(info["strokes"], 1471)
        self.assertGreater(info["saved_pct"], 23)
        old, new = gcode.parse(src), gcode.parse(out)

        def cuts(program):
            return Counter((tuple(m.pts), m.feed) for m in program.moves if m.kind == "cut")

        self.assertEqual(cuts(old), cuts(new))
        self.assertEqual(old.events, new.events)
        self.assertEqual(old.warnings, new.warnings)
        self.assertEqual(old.bounds(), new.bounds())
        self.assertEqual(len(old.moves), len(new.moves))
        for program, key in ((old, "before_mm"), (new, "after_mm")):
            length = sum(math.dist(m.pts[0][:2], m.pts[-1][:2])
                         for m in program.moves[2:] if m.kind == "rapid")
            self.assertAlmostEqual(length, info[key])

    def test_exact_reorder_and_transfers_exclude_entry_and_z(self):
        src = file_for(10, 30, 20, 40)
        out, info = optimize(src)
        self.assertEqual(out, file_for(10, 20, 30, 40))
        self.assertEqual((info["strokes"], info["moved"]), (4, 2))
        self.assertEqual(info["clearance_mm"], 5)
        self.assertTrue(info["changed"])
        self.assertEqual(info["before_mm"], 19 + 11 + 19)
        self.assertEqual(info["after_mm"], 9 * 3)
        self.assertEqual(info["saved_mm"], 22)
        self.assertAlmostEqual(info["saved_pct"], 100 * 22 / 49)
        self.assertTrue(json.dumps(info, allow_nan=False))
        self.assertEqual(optimize(src), (out, info))
        self.assertEqual(optimize(out)[0], out)

    def test_no_gain_does_not_change_one_two_or_many_strokes(self):
        for src in (file_for(1), file_for(1, 2), file_for(1, 2, 3, 5), file_for(1, 1, 1)):
            with self.subTest(src=src):
                out, info = optimize(src)
                self.assertEqual(out, src)
                self.assertFalse(info["changed"])
                self.assertEqual(info["moved"], 0)
                self.assertEqual(info["after_mm"], info["before_mm"])
                self.assertEqual(info["saved_mm"], info["saved_pct"])
                self.assertEqual(info["saved_pct"], 0)

    def test_preserve_comments_different_feeds_modal_axes_and_endings(self):
        def render(order):
            header = "g21\nG90G94\nG00Z+5\nM03S12000\n"
            blocks = [f"(штрих {i})\ng0x{i}y0 ; xy\nG1 Z-.3F{i+80}\nG1X{i+1} F{i+350}\nG1 Y1\nG0Z5\n"
                      for i in order]
            return (header + "".join(blocks) + "M05\nM02\n; end").replace("\n", "\r\n")
        out, _ = optimize(render([10, 30, 20, 40]))
        self.assertEqual(out, render([10, 20, 30, 40]))

    def test_order_locked_on_touching_overlapping_and_nested_xy_boxes(self):
        for segment in (stroke(30, 21), stroke(30, 20), stroke(30, 10)):
            # An unconstrained nearest-neighbour pass would visit X20 first.
            src = HEAD + stroke(0, 1) + segment + stroke(20, 21) + stroke(45, 46) + TAIL
            self.assertEqual(optimize(src)[0], src)
        src = HEAD + stroke(0, 1) + stroke(30, 22) + stroke(20, 21) + stroke(45, 46) + TAIL
        self.assertTrue(optimize(src)[1]["changed"])

    def test_seeded_routes_preserve_dependencies_and_source_blocks(self):
        rng = random.Random(505)
        for _ in range(10):
            xy = [tuple(rng.randrange(-15, 16) for _ in range(2)) for _ in range(22)]
            body = [f"; #{i}\nG0X{x}Y{y}\nG1Z-.2F100\nG1X{x+3}Y{y+4}Z-.45F340\nG0Z5\n"
                    for i, (x, y) in enumerate(xy)]
            original = list(range(len(xy)))
            src = HEAD + "".join(body) + TAIL
            result, info = optimize(src)
            order = [int(s[3:]) for s in result.splitlines() if s.startswith("; #")]
            self.assertEqual(sorted(order), original)
            self.assertEqual((order[0], order[-1]), (0, len(xy) - 1))
            self.assertEqual(result, HEAD + "".join(body[i] for i in order) + TAIL)
            for i, (x, y) in enumerate(xy):
                for j, (u, v) in enumerate(xy[:i]):
                    if abs(u - x) <= 3 and abs(v - y) <= 4:
                        self.assertLess(order.index(j), order.index(i))
            self.assertLessEqual(info["after_mm"], info["before_mm"])
            for route, key in ((original, "before_mm"), (order, "after_mm")):
                length = sum(math.dist((xy[i][0]+3, xy[i][1]+4), xy[j])
                             for i, j in zip(route, route[1:]))
                self.assertAlmostEqual(info[key], length)

    def test_reject_unsupported_modes_and_ambiguous_strokes(self):
        src = file_for(10, 30, 20, 40)
        for old, new in (("G21", "G20"), ("G90", "G91"), ("G94", ""), ("G17", "G17 G17"),
                         ("G21", "G21 M3"), ("G21", "G21 G54"), ("G21", "G21 G90.1"),
                         ("M3\n", ""), ("M3\n", "M3 S0\n"), ("M5\n", ""), ("M30", ""),
                         ("M30", "M30\nG0 X20"), ("M30", "M30\n% G0"),
                         ("G0 X20 Y0", "G0 X20"), ("G0 X20", "G0 Z5 X20"), ("G0 X20", "G0 X20 X25"),
                         ("G1 Z-0.190 F100", "G1 Z-.2"), ("G0 Z5.000", "G0 Z-1"),
                         ("G1 X21", "G2 X21"), ("G1 X21", "G1 X20"), ("G1 X21", "X21"),
                         ("G1 X21", "G1 S100 X21"), ("G1 X21", "G1 X21 Q1"),
                         ("G1 X21", "G1 X2E1"), ("G1 X21", "G1 X" + "9"*309),
                         ("G1 X21", "G1 X21 F0"), ("G1 X21", "G1 X21 (bad"),
                         ("F420\nG0 Z5.000", "F420\nG0 Z4.999"),
                         ("Z-0.330 F420", "Z0 F420"), ("Z-0.330 F420", "Z-0.33 F0"),
                         ("G0 X20", "M0\nG0 X20"), ("G0 X20", "G4 P1\nG0 X20"),
                         ("G0 X20", "M5\nM3\nG0 X20"), ("G0 X20", "M6 T2\nG0 X20")):
            with self.subTest(replacement=new), self.assertRaises(ValueError):
                optimize(src.replace(old, new, 1))

    def test_reject_large_or_empty_sources_before_planning(self):
        for src in ("", "G21 G90 G94", HEAD + TAIL, "\n"*100001, ";"+"x"*2049,
                    HEAD + stroke(1, 2)*4097 + TAIL):
            with self.assertRaises(ValueError):
                optimize(src)

    def test_reparse_detects_changed_feed_or_geometry(self):
        parse = gcode.parse
        src = file_for(10, 30, 20, 40)

        def changed_parse(text):
            prog = parse(text)
            if text != src:
                prog.moves[6].feed = 9999
            return prog

        with patch.object(gcode, "parse", changed_parse), self.assertRaisesRegex(ValueError, "подача"):
            optimize(src)
