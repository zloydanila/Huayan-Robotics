"""Скан 2026-12-18: поправка глубины Ferret по кадру, разброс узла без худшего кадра, одиночные спорные узлы
не блокируют карту (пятно -- блокирует)."""
import json
import os
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from test_milling_rescan import survey
from rawshan.processes.milling import scan_map as SM


class Flat(unittest.TestCase):
    def flat_file(self, bins, shape=(800, 1280)):
        d = tempfile.mkdtemp()
        path = os.path.join(d, "ferret_depth_flat.json")
        with open(path, "w", encoding="utf-8") as f:
            json.dump(dict(shape=list(shape), bins=bins), f)
        SM._FLAT.clear()
        p = patch.object(SM, "FLAT_FILE", path)
        p.start()
        self.addCleanup(p.stop)
        self.addCleanup(SM._FLAT.clear)

    def test_correction_added_only_where_depth_and_only_for_its_frame_size(self):
        self.flat_file([[0.2] * 4] * 4)
        depth = np.full((800, 1280), 250.0, np.float32)
        depth[0, 0] = 0
        out = SM.corrected_depth(SimpleNamespace(depth=depth))
        self.assertAlmostEqual(float(out[400, 640]), 250.2, places=4)
        self.assertEqual(out[0, 0], 0)
        small = np.full((60, 80), 250.0, np.float32)                   # синтетический кадр тестов -- без поправки
        self.assertIs(SM.corrected_depth(SimpleNamespace(depth=small)), small)

    def test_bilinear_between_bin_centres(self):
        self.flat_file([[0.0, 1.0]], shape=(800, 1280))
        F = SM.depth_flat((800, 1280))
        self.assertAlmostEqual(float(F[0, 320]), 0.0, places=2)          # центр левой ячейки
        self.assertAlmostEqual(float(F[0, 960]), 1.0, places=2)          # центр правой
        self.assertAlmostEqual(float(F[0, 640]), 0.5, places=2)

    def test_no_file_no_correction(self):
        with patch.object(SM, "FLAT_FILE", "/nonexistent/flat.json"):
            SM._FLAT.clear()
            d = np.ones((800, 1280), np.float32)
            self.assertIs(SM.corrected_depth(SimpleNamespace(depth=d)), d)


class Spread(unittest.TestCase):
    def test_one_far_frame_is_outvoted(self):
        stack = np.array([[[0.0]], [[0.1]], [[0.05]], [[0.9]]])
        med = np.nanmedian(stack, axis=0)
        self.assertLess(float(SM.robust_spread(stack, med)[0, 0]), 0.2)
        two = stack[[0, 3]]
        self.assertAlmostEqual(float(SM.robust_spread(two, np.nanmedian(two, axis=0))[0, 0]), 0.9)

    def test_cluster_size(self):
        m = np.zeros((6, 6), bool)
        m[1, 1] = m[4, 4] = True
        m[2:4, 2:4] = True
        self.assertEqual(SM.conflict_cluster(m), 4)


class Tolerance(unittest.TestCase):
    def test_isolated_nodes_noted_patch_blocks(self):
        s = survey()
        s._crop(s.H[0])[0, 12] = .7                                    # один узел у реза
        s.solve()
        self.assertEqual(s.quality["conflict"], 1)
        self.assertNotEqual(s.quality.get("state"), "blocked", s.error)
        self.assertTrue(any("отдельных узлов" in n for n in s.result.get("notes", [])), s.error)
        s = survey()
        s._crop(s.H[0])[0:3, 10:13] = .7                               # пятно 3x3 -- блок
        s.solve()
        self.assertGreaterEqual(s.quality["conflict"], 6)
        self.assertIsNone(s.candidate)
