"""Live 'which way can the arm go' edges on the camera picture: hysteresis and drawing (<1 s)."""
import time
import unittest

import numpy as np

from fakes import S


def probe(**dirs):
    d = {k: (dirs.get(k, "ok"), "") for k in ("right", "left", "up", "down")}
    return dict(j5=30.0, here=("ok", ""), dirs=d)


class LiveEdges(unittest.TestCase):
    def setUp(self):
        self.svc = S.RawshanService()

    def feed(self, p):
        self.svc._live = dict(self.svc._live_hysteresis(p), t=time.monotonic())
        return self.svc._live["dirs"]["right"][0]

    def test_worse_at_once_better_only_after_two_probes(self):
        self.assertEqual(self.feed(probe()), "ok")
        self.assertEqual(self.feed(probe(right="bad")), "bad")      # worse: at once
        self.assertEqual(self.feed(probe()), "bad")                 # one "ok" is not enough
        self.assertEqual(self.feed(probe(right="bad")), "bad")
        self.assertEqual(self.feed(probe()), "bad")
        self.assertEqual(self.feed(probe()), "ok")                  # two in a row

    def test_edges_are_drawn_into_the_picture(self):
        self.feed(probe(right="bad", up="warn"))
        img = np.zeros((400, 320, 3), np.uint8)
        self.svc._draw_live_edges(img)
        self.assertTrue((img[200, -3] == (102, 64, 255)).all())     # red strip on the right edge
        self.assertTrue((img[3, 160] == (60, 162, 230)).all())      # orange strip on top
        self.assertTrue(img[200, 160].sum() == 0)                   # the middle stays untouched

    def test_nothing_drawn_during_a_scan(self):
        self.feed(probe(right="bad"))
        self.svc._scan = dict(kind="scan")
        img = np.zeros((100, 100, 3), np.uint8)
        self.svc._draw_live_edges(img)
        self.assertEqual(int(img.sum()), 0)


if __name__ == "__main__":
    unittest.main()
