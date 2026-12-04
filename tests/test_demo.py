"""«Демо» (rawshan/station/demo.py) на поддельной руке: две точки, ход по суставам туда-обратно, замеры."""
import time
import unittest

import fakes
from rawshan.station.demo import Demo


class DemoTest(unittest.TestCase):
    def setUp(self):
        self.arm = fakes.FakeArm()
        self.log = []
        self.d = Demo(lambda text, level="info": self.log.append((level, text)))

    def at(self, xyz):
        self.arm.p[:3] = xyz
        self.arm.p[3:] = (180.0, 0, 0)

    def ticks(self, timeout=20.0):
        t0 = time.monotonic()
        while self.d.run is not None and time.monotonic() - t0 < timeout:
            self.d.tick(self.arm)
            time.sleep(0.01)
        return self.d.run is None

    def test_two_points_and_cycles(self):
        self.at((300, 0, 200))
        self.d.set_point(self.arm, 1)
        self.at((300, 400, 200))
        self.d.set_point(self.arm, 2)
        g = self.d.geometry()
        self.assertAlmostEqual(g["dist_mm"], 400.0, places=3)
        self.d.start(self.arm, cycles=2, speed=180, acc=300)        # рука в B: сначала подход к A
        self.assertEqual(self.d.run["legs"], [0, 1, 0, 1, 0])
        self.assertTrue(self.ticks(), self.log[-3:])
        L = self.d.last
        self.assertEqual(L["legs"], 4)                              # подход к A не считается
        self.assertGreater(L["tip_mm_s"], 0)
        self.assertEqual(L["dist_mm"], 400)
        self.assertEqual(len(self.arm.moves), 5)
        self.assertIn("готово", self.log[-1][1])

    def test_needs_points_and_stops(self):
        with self.assertRaises(RuntimeError):
            self.d.start(self.arm)
        self.at((300, 0, 200))
        self.d.set_point(self.arm, 1)
        self.at((500, 0, 200))
        self.d.set_point(self.arm, 2)
        self.d.start(self.arm, cycles=5, speed=5, acc=50)            # медленно -- успеем остановить
        self.d.tick(self.arm)
        with self.assertRaises(RuntimeError):
            self.d.set_point(self.arm, 1)                           # во время демо точки не трогаем
        self.d.stop("тест")
        self.assertIsNone(self.d.run)
        self.assertIn("остановлено", self.log[-1][1])

    def test_limits_are_clamped(self):
        self.at((300, 0, 200))
        self.d.set_point(self.arm, 1)
        self.at((300, 100, 200))
        self.d.set_point(self.arm, 2)
        self.d.start(self.arm, cycles=999, speed=5000, acc=1)
        r = self.d.run
        self.assertEqual((r["cycles"], r["speed"], r["acc"]), (50, 200.0, 20.0))   # заводской потолок
        self.d.stop()
        self.d.set_robot_limits(self.arm.read_joint_max_vel(), self.arm.read_joint_max_acc())
        self.d.start(self.arm, cycles=1, speed=5000, acc=5000)
        r = self.d.run
        self.assertEqual((r["speed"], r["acc"]), (120.0, 300.0))                   # самый «слабый» сустав
        self.assertEqual(self.d.info()["limits"]["speed"], (5.0, 120.0))
        self.d.stop()

    def test_go_to_a_point(self):
        self.at((300, 0, 200))
        self.d.set_point(self.arm, 1)
        self.at((300, 300, 200))
        self.d.go(self.arm, 1)
        self.assertTrue(self.ticks())
        self.assertEqual([round(v) for v in self.arm.p[:3]], [300, 0, 200])
        self.assertIsNone(self.d.last)                              # одиночный ход -- не замер


if __name__ == "__main__":
    unittest.main()
