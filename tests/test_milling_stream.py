"""Фрезеровка: G-code -> очередь MoveL / MoveC (rawshan/processes/milling/stream.py)."""
import math
import unittest

import numpy as np

from rawshan.processes.milling import gcode as G
from rawshan.processes.milling import stream as S

UCS = (100.0, 50.0, 20.0, 0.0, 0.0, 0.0)
RPY = (180.0, 0.0, 0.0)            # tool down: flange = tip + TCP along +Z of the base


def build(text, tcp=(0, 0, 0), lift=0.0, here=(100.0, 50.0, 60.0)):
    return S.build(G.parse(text), UCS, (0, 0, 0), RPY, tcp, here, lift)


class Build(unittest.TestCase):
    def test_lines_and_approach(self):
        cmds, pauses = build("G21 G90\nG0 Z5\nG0 X10 Y0\nG1 Z-1 F600\nG1 X40\nG0 Z5\nM30\n",
                             here=(130.0, 50.0, 60.0))                       # to the side, above the safe height
        self.assertEqual([c["kind"] for c in cmds], ["L"] * 7)
        self.assertEqual([c["line"] for c in cmds[:3]], [0, 0, 2])          # (up: already above) over, down
        self.assertAlmostEqual(cmds[0]["to"][2], 60.0)                       # over the first point at Z60
        self.assertAlmostEqual(cmds[0]["to"][0], 100.0)
        self.assertAlmostEqual(cmds[1]["to"][2], 20.0)                       # down to it: program start Z0
        low, _ = build("G21 G90\nG0 Z5\nG1 X10 F600\nM30\n", here=(150.0, 50.0, 22.0))
        self.assertEqual([c["line"] for c in low[:3]], [0, 0, 0])            # up, over, down
        self.assertAlmostEqual(low[0]["to"][2], 30.0)                        # top Z5 + 5 above the part
        cut = [c for c in cmds if c["line"] == 5][0]
        self.assertAlmostEqual(cut["speed"], 10.0)                           # F600 = 10 mm/s
        self.assertEqual(cmds[-1]["radius"], 0.0)                            # the last one stops
        self.assertTrue(all(0 < c["radius"] <= S.BLEND_MM for c in cmds[:-1]))
        self.assertEqual(pauses, {})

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


if __name__ == "__main__":
    unittest.main()
