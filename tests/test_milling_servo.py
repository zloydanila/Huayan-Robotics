"""Фрезеровка потоком (rawshan/processes/milling/servo.py): путь -> скорости -> точки через равное время."""
import math
import unittest

import numpy as np

from rawshan.processes.milling import servo as SV


class Servo(unittest.TestCase):
    def test_a_corner_is_passed_slowly_and_exactly(self):
        P = np.array([[0.0, 0, 0], [50, 0, 0], [50, 50, 0]])
        feed = np.array([30.0, 30.0])
        v = SV.speeds(P, feed, 2500.0)
        self.assertEqual((v[0], v[-1]), (0.0, 0.0))
        self.assertLess(v[1], 10.0)                                  # 90 deg: sqrt(2500 * 0.01 * 2.41) ~ 7.8 mm/s
        pos, seg, frac, T = SV.sample(P, v, feed, 2500.0)
        self.assertTrue(np.allclose(pos[-1], P[-1]))
        d = np.min(np.stack([np.abs(pos[:, 1]), np.abs(pos[:, 0] - 50)]), axis=0)
        self.assertLess(d.max(), 1e-9)                               # always ON the two segments: no corner cut
        self.assertGreater(T, 100.0 / 30.0)

    def test_speed_and_acceleration_stay_in_limits(self):
        t = np.linspace(0, 2 * math.pi, 2000)
        P = np.c_[25 * np.cos(t), 25 * np.sin(t), np.zeros_like(t)]  # a circle of 0.08 mm segments, like CAM
        feed = np.full(len(P) - 1, 40.0)
        v = SV.speeds(P, feed, 1000.0)
        pos, _s, _f, T = SV.sample(P, v, feed, 1000.0)
        sp = np.linalg.norm(np.diff(pos, axis=0), axis=1) / SV.DT_S
        self.assertLess(sp.max(), 40.0 * 1.02)
        self.assertGreater(np.median(sp), 35.0)                      # the queue of MoveL could not get there
        self.assertLess(T, 2 * math.pi * 25 / 40.0 + 0.2)

    def test_chunks_split_at_pauses_and_follow_the_slider(self):
        cmds = [dict(kind="L", to=(10.0, 0, 0, 180, 0, 0), speed=20.0, line=1, length=10.0),
                dict(kind="L", to=(20.0, 0, 0, 180, 0, 0), speed=20.0, line=2, length=10.0),
                dict(kind="C", to=(40.0, 0, 0, 180, 0, 0), via=(30.0, 10, 0, 180, 0, 0), speed=20.0, line=3,
                     length=31.4)]
        ch = SV.chunks(cmds, {1: "включите шпиндель"}, (0.0, 0, 0, 180, 0, 0), 2500.0, 100)
        self.assertEqual(len(ch), 2)
        self.assertIsNone(ch[0]["pause_k"])
        self.assertEqual(ch[1]["pause_k"], 1)
        self.assertTrue(np.allclose(ch[0]["poses"][-1][:3], (10, 0, 0)))
        self.assertTrue(np.allclose(ch[1]["poses"][-1][:3], (40, 0, 0)))
        arc = ch[1]["poses"][:, :3][ch[1]["cmd"] == 2]
        r = np.linalg.norm(arc[:, :2] - (30, 0), axis=1)
        self.assertLess(np.abs(r - 10).max(), 0.01)                  # the arc stays on its circle
        slow = SV.chunks(cmds, {}, (0.0, 0, 0, 180, 0, 0), 2500.0, 50)
        fast = SV.chunks(cmds, {}, (0.0, 0, 0, 180, 0, 0), 2500.0, 100)
        self.assertGreater(slow[0]["seconds"], 1.8 * fast[0]["seconds"])

    def test_g4_is_a_holding_chunk(self):
        cmds = [dict(kind="L", to=(10.0, 0, 0, 180, 0, 0), speed=20.0, line=1, length=10.0),
                dict(kind="L", to=(20.0, 0, 0, 180, 0, 0), speed=20.0, line=2, length=10.0, dwell_s=0.5)]
        ch = SV.chunks(cmds, {}, (0.0, 0, 0, 180, 0, 0), 2500.0, 100)
        self.assertEqual(len(ch), 3)                                         # подъезд, пауза, остаток
        before, hold, after = ch
        self.assertGreaterEqual(len(hold["poses"]), 48)
        self.assertLess(float(np.ptp(hold["poses"], axis=0).max()), 1e-9)    # суставы стоят на месте
        self.assertAlmostEqual(hold["seconds"], 0.5, delta=0.02)
        slow = SV.chunks(cmds, {}, (0.0, 0, 0, 180, 0, 0), 2500.0, 100, playback_dt=.02)
        for i in (0, 2):
            np.testing.assert_array_equal(slow[i]["poses"], ch[i]["poses"])
            np.testing.assert_array_equal(slow[i]["cmd"], ch[i]["cmd"])
            self.assertEqual(slow[i]["seconds"], 2 * ch[i]["seconds"])
        self.assertEqual(slow[1]["seconds"], .5)
        self.assertEqual(len(slow[1]["poses"]), 25)
        self.assertTrue(np.allclose(hold["poses"][0], before["poses"][-1]))   # пауза -- в точке стыка
        self.assertTrue(np.allclose(after["poses"][0], hold["poses"][0]))
        self.assertAlmostEqual(sum(c["seconds"] for c in ch), before["seconds"] + after["seconds"] + 0.5,
                               delta=0.03)

    def test_pause_on_the_dwell_point_comes_before_it(self):
        cmds = [dict(kind="L", to=(10.0, 0, 0, 180, 0, 0), speed=20.0, line=1, length=10.0),
                dict(kind="L", to=(20.0, 0, 0, 180, 0, 0), speed=20.0, line=2, length=10.0, dwell_s=0.3)]
        ch = SV.chunks(cmds, {1: "включите шпиндель"}, (0.0, 0, 0, 180, 0, 0), 2500.0, 100)
        self.assertEqual(len(ch), 3)
        self.assertIsNone(ch[0]["pause_k"])
        self.assertEqual(ch[1]["pause_k"], 1)                                # просьба -- ДО паузы
        self.assertIsNone(ch[2]["pause_k"])

    def test_angles_do_not_wrap_the_wrist_round(self):
        cmds = [dict(kind="L", to=(10.0, 0, 0, 180.0, 0, 0), speed=20.0, line=1, length=10.0)]
        ch = SV.chunks(cmds, {}, (0.0, 0, 0, -179.9, 0, 0), 2500.0, 100)
        self.assertLess(np.ptp(ch[0]["poses"][:, 3]), 0.2)


if __name__ == "__main__":
    unittest.main()
