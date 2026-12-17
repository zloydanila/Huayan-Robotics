"""Эквивалентность пакетных расчётов скана без таймеров, камеры и робота."""
import unittest
from types import SimpleNamespace

import numpy as np

from rawshan.processes.milling import scan_map as SM, scan_quality as Q


def cut(*xy):
    return SimpleNamespace(kind="cut", pts=[(*pt, -0.2) for pt in xy])


class ScanBatchesTest(unittest.TestCase):
    def test_equal_counts_keep_own_pixels_and_rejection_thresholds(self):
        # В одном пакете присутствуют и хорошие узлы, и узлы с нарушением допуска.
        values = [np.zeros(9), np.arange(10) / 10, np.full(11, 30.),
                  np.arange(10), np.full(11, -30.01), np.linspace(-1, 0, 10),
                  np.linspace(-.6, .6, 11), np.linspace(-.9, .9, 12)]
        heights = np.concatenate(values)
        keys = np.repeat(np.arange(len(values)), list(map(len, values)))
        order = np.random.default_rng(16).permutation(len(keys))
        xyz = np.c_[keys % 4 * 5, keys // 4 * 5, heights][order] + [4., -2., 0.]
        shot = SimpleNamespace(depth=np.full((1, len(keys)), 250.),
                               _project=lambda u, v, d: xyz[u])
        got = SM.sample_heights(shot, np.arange(4)*5., np.arange(2)*5., [4., -2., 0.])
        expected = np.full(8, np.nan)
        for key, group in enumerate(values):
            low, med, high = np.percentile(group, [10, 50, 90])
            if len(group) >= 10 and abs(med) <= 30. and high - low <= 1.2:
                expected[key] = med
        np.testing.assert_array_equal(got, expected.reshape(2, 4))
        # У кадра есть глубина, но ни одной опоры внутри сетки.
        self.assertTrue(np.isnan(SM.sample_heights(
            shot, np.arange(4)*5., np.arange(2)*5., [100., 0., 0.])).all())

    def test_resample_polyline_with_short_long_zero_and_rapid_segments(self):
        moves = [cut((0, 0), (0, 0)), cut((0, 0), (2.5, 0), (8, .25)),
                 SimpleNamespace(kind="rapid", pts=[(8, .25, 5.), (100, 10, 5.)]),
                 cut((100, 10), (100, 17.5))]
        zero = [4.1, -2.3, 0.]
        got = SM.cut_path(SimpleNamespace(moves=moves), zero)
        expected = [[0, 0], [0, 0], [0, 0], *np.linspace([2.5, 0], [8, .25], 3, endpoint=False),
                    [8, .25], [100, 10], [100, 12.5], [100, 15], [100, 17.5]]
        np.testing.assert_array_equal(got, np.asarray(expected) + zero[:2])

    def test_limit_applies_to_interpolated_sum_even_when_each_move_fits(self):
        moves = [cut((0, 0), (1_250_000, 0))] * 2
        with self.assertRaisesRegex(RuntimeError, "Слишком длинная"):
            SM.cut_path(SimpleNamespace(moves=moves), [0., 0., 0.])
        with self.assertRaisesRegex(RuntimeError, "Нет ходов"):
            SM.cut_path(SimpleNamespace(moves=[]), [0., 0., 0.])

    def test_mask_and_interpolation_support_are_union_of_isolated_moves(self):
        moves = [cut((1, 1), (12, 0)), cut((12, 0), (12, 21)),
                 cut((12, 21), (12, 21)), cut((49, 18), (60, 19))]
        xs, ys = np.arange(0., 71., 5.), np.arange(0., 31., 3.)

        def masks(parts):
            support = np.zeros((len(ys), len(xs)), bool)
            mask = Q.path_mask(SimpleNamespace(moves=parts), [.1, -.2], xs, ys, 8., support=support)
            return np.stack((mask, support))

        np.testing.assert_array_equal(masks(moves), np.logical_or.reduce([masks([m]) for m in moves]))


if __name__ == "__main__":
    unittest.main()
