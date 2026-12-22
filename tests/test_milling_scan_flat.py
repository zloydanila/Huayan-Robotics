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
from rawshan.processes.milling.surface_camera import Shot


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


class FrameEdges(unittest.TestCase):
    """2026-12-22: края кадра Ferret не идут ни в карту, ни в план обхода."""
    def shot(self):
        depth = np.full((800, 1280), 250.0, np.float32)
        depth[:, :400] = 251.0                                         # ложная ступенька у краёв
        depth[:, 1160:] = 251.0
        t = np.diag([1.0, -1.0, -1.0, 1.0])
        t[2, 3] = 250.0
        return Shot(depth, SimpleNamespace(cx=640.0, cy=400.0, fx=1000.0, fy=1000.0), t, b"")

    def test_edges_out_of_map_and_plan_frame_untouched(self):
        s = self.shot()
        before = s.depth.copy()
        xs, ys = np.arange(-150.0, 151.0, 5.0), np.arange(-80.0, 81.0, 5.0)
        with patch.object(SM, "FLAT_FILE", "/nonexistent/flat.json"):
            SM._FLAT.clear()
            z = SM.sample_heights(s, xs, ys, np.zeros(3))
        self.assertTrue(np.isnan(z[:, xs < -65]).all())
        self.assertTrue(np.isnan(z[:, xs > 135]).all())
        mid = z[:, (xs > -55) & (xs < 125)]
        np.testing.assert_allclose(mid, 0.0, atol=1e-3)
        lo, hi = SM.footprint(s)
        self.assertGreater(lo[0], -61)
        self.assertLess(hi[0], 131)
        np.testing.assert_array_equal(s.depth, before)

    def test_other_frame_sizes_not_trimmed(self):
        d = np.ones((60, 80), np.float32)
        self.assertIs(SM.trim_edges(d), d)


class Spread(unittest.TestCase):
    def test_one_far_frame_is_outvoted(self):
        stack = np.array([[[0.0]], [[0.1]], [[0.05]], [[0.9]]])
        med = np.nanmedian(stack, axis=0)
        self.assertLess(float(SM.robust_spread(stack, med)[0, 0]), 0.2)
        two = stack[[0, 3]]
        self.assertAlmostEqual(float(SM.robust_spread(two, np.nanmedian(two, axis=0))[0, 0]), 0.9)

    def spread(self, *values):
        stack = np.array(values, float)[:, None, None]
        return float(SM.robust_spread(stack, np.nanmedian(stack, axis=0))[0, 0])

    def test_outliers_allowed_grow_with_frames_up_to_a_quarter(self):
        self.assertGreater(self.spread(0, 0, 0, 0, 0, .6, -.6), .5)            # 7 кадров: два выброса -- спорный
        self.assertLess(self.spread(0, 0, 0, 0, 0, 0, .6, -.6), .5)            # 8: два из восьми -- нет
        self.assertGreater(self.spread(0, 0, 0, 0, 0, .6, .6, .6), .5)         # 8: три -- спорный
        self.assertLess(self.spread(0, 0, 0, 0, 0, 0, .6, -.6, np.nan), .5)    # нет данных -- не кадр
        self.assertGreater(self.spread(0, 0, 0, .6, -.6, np.nan, np.nan, np.nan), .5)

    def test_step_seen_by_a_third_of_many_frames_is_conflict(self):
        for n in range(4, 17):                                                 # сбитая группа кадров
            k = max(2, int(np.ceil(n / 3)))
            self.assertGreater(self.spread(*[0.] * (n - k), *[.8] * k), .5, n)

    def test_noise_does_not_raise_conflicts_with_frame_count(self):
        rng = np.random.default_rng(1)
        share = {}
        for n in (6, 16):
            z = rng.normal(0, .08, (n, 100, 100))
            z += (rng.random(z.shape) < .04) * rng.choice([-.6, .6], z.shape)
            share[n] = float((SM.robust_spread(z, np.median(z, axis=0)) > .5).mean())
        self.assertLess(share[16], .02)
        self.assertLessEqual(share[16], share[6])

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


class MaterialEdge(unittest.TestCase):
    def test_edge_found_with_kerb_band(self):
        xs, ys = np.arange(0, 100.1, 5.), np.arange(0, 80.1, 5.)
        X, Y = np.meshgrid(xs, ys)
        Z = 0.002 * X - 0.001 * Y
        Z[Y < 12] -= 8.0                                               # за краем листа пол на 8 мм ниже
        off, kerb = SM.material_edge(Z, xs, ys)
        self.assertTrue(off[Y < 12].all() and not off[Y >= 12].any())
        self.assertTrue(kerb[(Y >= 12) & (Y < 17)].all())             # 5 мм у кромки
        self.assertFalse(kerb[Y >= 20].any())
        flat = 0.002 * X
        self.assertFalse(SM.material_edge(flat, xs, ys)[0].any())

    def test_edge_beside_the_path_passes_path_over_edge_refused(self):
        s = survey()
        for h in s.H:
            h[:2, :] -= 8.0                                            # обрыв в запасе под нижним краем программы
        s.solve()
        self.assertEqual(s.quality["conflict"], 0)
        self.assertFalse(s.off_path.any())
        self.assertNotIn("край материала", s.error)
        s = survey()
        for h in s.H:
            h[:SM.EXT + 3, :] -= 8.0                                   # край заходит на рисунок (G1 по Y=0)
        s.solve()
        self.assertIsNone(s.candidate)
        self.assertIn("заходит за край материала", s.error)
