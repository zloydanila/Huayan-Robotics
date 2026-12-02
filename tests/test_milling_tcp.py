"""Milling, TCP from touches of one point (rawshan/processes/milling/tcp.py) -- synthetic touches."""
import unittest

import numpy as np

from rawshan.processes.milling import tcp as T
from rawshan.processes.milling import ucs as U

TRUE_T = np.array([0.8, -1.3, 287.4])          # tip ~29 cm below the flange, slightly off-axis
POINT = np.array([520.0, -140.0, 35.0])
TILTS = [(180, 0, 0), (155, 10, 30), (180, 28, -60), (205, -12, 120), (170, -25, 200), (190, 20, 75)]


def touches(noise=0.0, seed=1):
    rng = np.random.default_rng(seed)
    out = []
    for a in TILTS:
        r = U.rot(*a)
        p = POINT - r @ TRUE_T + rng.normal(0, noise, 3)
        out.append([*p, *a])
    return out


class Tcp(unittest.TestCase):
    def test_exact(self):
        s = T.solve(touches())
        self.assertTrue(np.allclose(s["tcp"], TRUE_T, atol=1e-3))
        self.assertTrue(np.allclose(s["point"], POINT, atol=1e-3))
        self.assertLess(s["rms"], 1e-3)

    def test_four_noisy_touches(self):
        s = T.solve(touches(noise=0.2)[:4])
        self.assertLess(np.linalg.norm(np.subtract(s["tcp"], TRUE_T)), 1.5)
        self.assertLess(s["rms"], 0.5)

    def test_a_sloppy_touch_shows(self):
        t = touches()
        t[2][0] += 3.0                              # this touch missed the point by 3 mm
        s = T.solve(t)
        self.assertEqual(int(np.argmax(s["residuals"])), 2)

    def test_tip(self):
        pose = touches()[3]
        self.assertTrue(np.allclose(T.tip(pose, TRUE_T), POINT, atol=1e-6))

    def test_refusals(self):
        with self.assertRaises(T.TcpError):
            T.solve(touches()[:2])
        same = [[500 + i, 0, 300, 180, 0, i * 2] for i in range(4)]
        with self.assertRaises(T.TcpError):
            T.solve(same)


if __name__ == "__main__":
    unittest.main()
