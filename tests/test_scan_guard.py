"""Look-ahead obstacle guard during a scan (modules/wall_scan_test/scan_guard.py), synthetic depth."""
import os
import sys
import unittest

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "modules", "wall_scan_test"))

import scan_guard as G  # noqa: E402

H, W = 800, 1280


def wall(dist=260.0, noise=0.5, seed=0):
    rng = np.random.default_rng(seed)
    return (dist + rng.normal(0, noise, (H, W))).astype(np.float32)


def feed(guard, frames):
    out = None
    for d in frames:
        out = guard.update(d, 260.0) or out
    return out


class Guard(unittest.TestCase):
    def setUp(self):
        self.g = G.ScanGuard(260.0)
        feed(self.g, [wall(seed=i) for i in range(G.GUARD_BASELINE_FRAMES)])   # clean start
        self.assertIsNotNone(self.g.baseline)

    def test_clean_wall_never_stops(self):
        self.assertIsNone(feed(self.g, [wall(seed=100 + i) for i in range(30)]))

    def test_tilted_wall_and_small_relief_pass(self):
        d = wall()
        d += np.linspace(-25, 25, W)[None, :].astype(np.float32)   # wall at ~10 deg across the frame
        d[300:400, 900:1100] -= 40.0                               # a 4 cm socket box
        self.assertIsNone(feed(self.g, [d] * 5))

    def test_pipe_ahead_stops_before_it_reaches_the_centre(self):
        d = wall()
        d[:, 1100:] = 180.0                                        # 8 cm pipe at the right edge
        r = feed(self.g, [d] * G.GUARD_CONFIRM_FRAMES)
        self.assertEqual(r["kind"], "near")
        self.assertIn("справа", r["text"])
        self.assertIn("8 см", r["text"])

    def test_one_glitch_frame_does_not_stop(self):
        d = wall()
        d[:, 1100:] = 180.0
        self.assertIsNone(feed(self.g, [d, wall(), d, wall()]))

    def test_too_close_to_measure_shows_as_a_hole(self):
        d = wall()
        d[:300, :500] = 0.0                                        # top-left lost its depth
        r = feed(self.g, [d] * G.GUARD_CONFIRM_FRAMES)
        self.assertEqual(r["kind"], "blind")
        self.assertIn("вверху слева", r["text"])

    def test_shadow_band_seen_at_the_start_is_not_an_obstacle(self):
        g = G.ScanGuard(260.0)
        d = wall()
        d[:, :400] = 0.0                                           # projector shadow at the left edge, always there
        feed(g, [d] * G.GUARD_BASELINE_FRAMES)
        self.assertIsNone(feed(g, [d] * 10))

    def test_no_baseline_far_from_the_wall(self):
        g = G.ScanGuard(260.0)
        for _ in range(20):
            g.update(wall(dist=400.0), 400.0)                      # still approaching: no baseline yet
        self.assertIsNone(g.baseline)

    def test_where_words(self):
        self.assertEqual(G.where_words(0), "вверху слева")
        self.assertEqual(G.where_words(4), "в центре")
        self.assertEqual(G.where_words(5), "справа")
        self.assertEqual(G.where_words(7), "внизу в центре")


if __name__ == "__main__":
    unittest.main()
