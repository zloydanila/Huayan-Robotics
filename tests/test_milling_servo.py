"""Фрезеровка потоком (rawshan/processes/milling/servo.py): путь -> скорости -> точки через равное время."""
import math
import unittest

import numpy as np

from rawshan.processes.milling import servo as SV


def _raw(cmds):
    P = np.array([[0.0, 0, 0], [50, 0, 0], [50, 50, 0]])
    feed = np.array([60.0, 60.0])
    return P, SV.speeds(P, feed, 2500.0), feed


class Servo(unittest.TestCase):
    def test_jerk_is_limited_and_path_kept(self):
        """2026-12-15: на 2500 мм/с² длинная рука тряслась. Скорость по пути -- S-образная, точки -- на ломаной."""
        cmds = [dict(kind="L", to=(50.0, 0, 0, 180, 0, 0), speed=60.0, line=1),
                dict(kind="L", to=(50.0, 50, 0, 180, 0, 0), speed=60.0, line=2)]
        ch = SV.chunks(cmds, {}, (0.0, 0, 0, 180, 0, 0), 2500.0)
        poses = np.concatenate([c["poses"] for c in ch])
        d = np.min(np.stack([np.abs(poses[:, 1]), np.abs(poses[:, 0] - 50)]), axis=0)
        self.assertLess(d.max(), 1e-9)                               # геометрия не тронута
        np.testing.assert_allclose(poses[0, :3], [0, 0, 0])
        np.testing.assert_allclose(poses[-1, :3], [50, 50, 0])
        s = poses[:, 0] + poses[:, 1]                                # путь по ломаной (не по хордам у угла)
        dt = SV.DT_S
        acc = np.diff(s, 2) / dt ** 2
        jerk = np.abs(np.diff(acc)) / dt
        self.assertLess(np.abs(acc).max(), 2500 * 1.05)
        self.assertLess(jerk.max(), 2500 / SV.SMOOTH_S * 1.3)        # без сглаживания -- скачок 2500 за такт
        pos = SV.sample(*_raw(cmds), 2500.0)[0]
        raw = np.abs(np.diff(np.diff(np.diff(pos[:, 0] + pos[:, 1])))) / dt ** 3
        self.assertGreater(raw.max(), jerk.max() * 2)

    def test_rapid_cannot_bleed_into_plunge_or_exit(self):
        for acc in (50., 300., 2500.):
            p = [(0., 0., 5.), (0., 0., 1.), (0., 0., -.4), (5., 0., -.4), (5., 0., 5.)]
            f = [300., 100./60., 7., 300.]
            cmds = [dict(kind="L", to=(*pt, 0, 90, 0), speed=v) for pt, v in zip(p[1:], f)]
            chunk, = SV.chunks(cmds, {}, (*p[0], 0, 90, 0), acc)
            xyz = chunk["poses"][:, :3]
            # Arc length on these axis-aligned segments is the L1 displacement.
            length = np.r_[0., np.linalg.norm(np.diff(p, axis=0), axis=1)]
            travel = np.r_[0., np.cumsum(np.abs(np.diff(xyz, axis=0)).sum(axis=1))]
            ideal_time = np.cumsum(length / np.r_[1., f])
            self.assertLessEqual(np.max(np.diff(np.interp(travel, length.cumsum(), ideal_time))), SV.DT_S + 1e-8)
            self.assertAlmostEqual(travel[-1], length.sum())
            self.assertTrue(np.all(np.diff(chunk["cmd"]) >= 0))
            self.assertGreaterEqual(xyz[:, 2].min(), -.400001)
            self.assertLess(np.linalg.norm(np.diff(xyz, 2, axis=0), axis=1).max() / SV.DT_S**2, acc * 1.5)

    def test_low_acceleration_plunge_does_not_stall_at_feed_change(self):
        for acc in (50., 300.):
            slow = 100. / 60
            cmds = [dict(kind="L", to=(0, 0, z, 0, 0, 0), speed=v)
                    for z, v in ((1., 300.), (-.4, slow))]
            chunk, = SV.chunks(cmds, {}, (0, 0, 5., 0, 0, 0), acc)
            z = chunk["poses"][:, 2]
            k = np.flatnonzero(z <= 1.)[0]
            speed = -np.diff(z) / SV.DT_S
            self.assertGreater(np.min(speed[k-3:k+5]), slow * .98)
            self.assertLessEqual(np.max(speed[k:]), slow + 1e-8)
            jerk = np.abs(np.diff(z, n=3)) / SV.DT_S**3
            self.assertLess(jerk[k-6:k+5].max(), acc / SV.SMOOTH_S * 1.01)

    def test_long_steady_feed_and_low_acceleration_corner(self):
        p = np.array([[0., 0, 0], [100., 0, 0], [100., 100., 0]])
        v = SV.speeds(p, np.array([7., 7.]), 50.)
        self.assertLessEqual(v[1] * np.sqrt(2), 50 * SV.DT_S + 1e-9)
        cmds = [dict(kind="L", to=(*pt, 0, 90, 0), speed=7.) for pt in p[1:]]
        chunk, = SV.chunks(cmds, {}, (*p[0], 0, 90, 0), 50.)
        d = np.linalg.norm(np.diff(chunk["poses"][:, :3], axis=0), axis=1)
        self.assertGreater(np.median(d) / SV.DT_S, 6.99)
        self.assertLess(np.max(d) / SV.DT_S, 7.000001)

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


class JointFilterTest(unittest.TestCase):
    """Углы контроллера с шагом 0,001° -> модель + плавная поправка: шум уходит, путь и калибровка остаются."""

    def setup(self, n=400):
        t = np.linspace(0, 1, n)[:, None]
        nom = np.c_[10 + 5 * t, -20 + 3 * t ** 2, 90 - 4 * t, np.sin(3 * t), 30 + t, -t]
        off = 0.05 * np.sin(2 * np.pi * (2 * t + np.arange(6) / 6))       # калибровка контроллера, плавная
        return nom, off, np.round(nom + off, 3)

    def run_filter(self, nom, raw, chunk=37):
        f = SV.JointFilter()
        out = []
        for k in range(len(raw)):
            f.add(raw[k], nom[k])
            if k % chunk == 0:
                out += f.take()
        out += f.take(final=True)
        return f, np.array(out)

    def test_removes_rounding_noise_keeps_calibration(self):
        nom, off, raw = self.setup()
        f, out = self.run_filter(nom, raw)
        self.assertTrue(f.ok)
        self.assertEqual(len(out), len(raw))
        true = nom + off
        self.assertLess(np.abs(out - true).max(), 0.0012)                  # не хуже округления
        noise = lambda q: np.abs(np.diff(q - true, 2, axis=0)).max()      # noqa: E731
        self.assertLess(noise(out), noise(raw) / 4)

    def test_streaming_window_is_bounded_and_packet_independent(self):
        nom, _, raw = self.setup(4000)
        f = SV.JointFilter()
        out = []
        for model, controller in zip(nom, raw):
            f.add(controller, model)
            out.extend(f.take())
            self.assertLessEqual(max(map(len, (f.d, f.raw, f.nom))), 2*f.half)
        out = np.asarray(out + f.take(final=True))
        np.testing.assert_array_equal(out[[0, -1]], raw[[0, -1]])
        np.testing.assert_allclose(out, self.run_filter(nom, raw, 113)[1], atol=1e-10)
        self.assertLessEqual(np.abs(raw - out).max(), SV.FILTER_CORRECTION_DEG + 1e-10)

    def test_falls_back_to_controller_angles(self):
        nom, off, raw = self.setup()
        nom = nom.copy()
        nom[200:, 3] += 30.0                                               # другая ветвь у модели
        f, out = self.run_filter(nom, raw)
        self.assertFalse(f.ok)
        self.assertEqual(len(out), len(raw))
        np.testing.assert_allclose(out[200:], raw[200:])
        self.assertLess(np.abs(out[:200] - (nom + off)[:200]).max(), 0.0012)
        f, out = self.run_filter([None] * len(raw), raw)
        np.testing.assert_allclose(out, raw)
