"""Опора интерполяции на кромке. Все матрицы высот синтетические."""
import json
from pathlib import Path
import unittest

import numpy as np

from rawshan.processes.milling import gcode, scan_map as SM
from test_milling_rescan import survey


def stroke(y):
    """Прямой штрих над выемкой в материале между X=25 и X=75."""
    prog = gcode.parse(f"G0 Z5\nG0 X0 Y{y}\nG1 Z-0.2 F200\nG1 X100\nG0 Z5\nG0 Y80")
    s = SM.ScanSurvey(prog, "edge", [0.]*3, survey().corners, [0.]*6, [0.]*3, np.zeros(3))
    s.H = [np.zeros((len(s.ye), len(s.xe))) for _ in range(2)]
    for h in s.H:
        h[:SM.EXT + 1, 8:-8] = -8.
    s.solve()
    return s


class ScanMaterialEdge(unittest.TestCase):
    def test_partial_weight_on_low_nodes_rejected_even_with_nearest_on_material(self):
        s = stroke(4)
        edge = s.snapshot()["scan"]["quality"]["material_edge"]
        self.assertEqual(edge["off_path"], 0)
        self.assertEqual(edge["mask"][0][10], "3")
        self.assertEqual(edge["mask"][1][10], "4")
        self.assertGreater(edge["support_off"], 0)
        self.assertTrue(edge["blocked"])
        self.assertFalse(s.can_control or s.quality["can_rescan"])
        self.assertIsNone(s.candidate)
        self.assertIn("опоры", s.error)
        json.dumps(s.snapshot(), allow_nan=False)

    def test_kerb_only_blocks_if_needed_for_interpolation(self):
        s = stroke(9)
        edge = s.quality["material_edge"]
        self.assertFalse(s.off_path.any() or s.kerb_path.any())
        self.assertEqual(edge["support_off"], 0)
        self.assertGreater(edge["support_kerb"], 0)
        self.assertIsNone(s.candidate)

        s = stroke(10)
        edge = s.quality["material_edge"]
        self.assertFalse(edge["blocked"])
        self.assertIsNone(edge["bounds_mm"])
        self.assertEqual(edge["mask"][1][10], "2")
        self.assertIsNotNone(s.candidate, s.error)
        self.assertLess(s.quality["coverage"], 100)
        self.assertNotIn("Вся полоса", s.quality["note"])

    def test_missing_off_and_kerb_do_not_overlap_or_count_as_data(self):
        s = stroke(4)
        # Один кадр на фоне, один у кромки, один на материале.
        s._crop(s.H[0])[0:3, 10] = np.nan
        s.solve()
        q = s.quality
        edge = q["material_edge"]
        self.assertEqual(q["single"], 1)
        self.assertEqual(q["measured"], q["consistent"])
        self.assertEqual(q["path_nodes"], q["measured"] + q["weak"] + q["edge_missing"] +
                         edge["off_band"] + edge["kerb_band"])
        for h in s.H:
            h.fill(0.)
        s.solve()
        self.assertIsNone(s.quality["material_edge"])
        self.assertEqual(s.quality["coverage"], 100.)
        self.assertIsNotNone(s.candidate, s.error)

    def test_ambiguous_plateaus_do_not_establish_a_surface(self):
        s = survey()
        mid = len(s.ye) // 2
        for h in s.H:
            h[:mid] = -8.
            h[mid] = np.nan  # Ровно половина измерений на каждом уровне.
        s.solve()
        self.assertIn("отделить", s.error)
        self.assertIsNone(s.candidate)
        for h in s.H:
            h[:mid + 4] = -8.  # Теперь в поле больше фона, чем материала.
        s.solve()
        self.assertIn("отделить", s.quality["edge_error"])
        self.assertFalse(s.can_control)
        self.assertIsNone(s.candidate)

    def test_gerb_a4_two_possible_edges(self):
        # Примеры, дающие то же число ближайших узлов, что и два отказа.
        # Они не восстанавливают геометрию реальных заготовок по сводке.
        path = Path(__file__).resolve().parents[1] / "Gerb_A4" / "Gerb_A4_V30.nc"
        corners = [[0, 0, 0], [208, 0, 0], [0, 295, 0], [208, 295, -.714]]
        s = SM.ScanSurvey(gcode.parse(path.read_text(encoding="utf-8")), "a4", [0.]*3,
                          corners, [0.]*6, [0.]*3, np.zeros(3))
        x, y = np.meshgrid(s.xe, s.ye)
        bottom = np.where(y < 49.4 - .048*(x - 105), -9., 0.)
        bottom[(x-5)**2 + (y-35)**2 < 7**2] = np.nan
        left = np.where(x < 10.8 + .016*y, -9., 0.)
        for z, count, measured in [(bottom, 229, 1609), (left, 69, 1820)]:
            with self.subTest(count=count):
                s.H = [z.copy() for _ in range(13)]
                s.solve()
                q = s.quality
                edge = q["material_edge"]
                self.assertEqual(edge["off_path"], count)
                self.assertGreater(edge["support_off"], count)
                self.assertEqual((q["measured"], q["consistent"]), (measured, measured))
                self.assertEqual(2119, measured + edge["off_band"] + edge["kerb_band"])
                self.assertEqual(q["state"], "blocked")
                self.assertIsNone(s.candidate)
                self.assertFalse(q["can_control"] or q["can_rescan"])


if __name__ == "__main__":
    unittest.main()
