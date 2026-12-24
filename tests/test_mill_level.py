"""«Параллельно поверхности» и UCS по камере: синтетические снимки и поддельная рука, без USB и робота."""
import math
import os
import tempfile
import time
import unittest
from unittest.mock import patch

import numpy as np

import fakes
from apps.mill import level as A
from rawshan.hw.camera.intrinsics import Intrinsics  # noqa: E402
from rawshan.processes.milling import level as L, scan_map as SM, surface_camera as SC, ucs as U
from rawshan.processes.milling.machine import Machine

INTR = Intrinsics(width=1280, height=800, fx=956.29, fy=956.29, cx=635.47, cy=395.57)
CAM = [0., -70., 5.]                       # камера на фланце, смотрит вдоль его Z


def normal(ax, ay):
    n = np.array([math.tan(math.radians(ax)), math.tan(math.radians(ay)), 1.])
    return n / np.linalg.norm(n)


def shot_of(pose, n, frame=None, step=None, blocked=""):
    """Плоскость с нормалью n через (300, 100, 0). transform -- в базе или в осях frame (как surface_camera.capture)."""
    r = U.rot(*pose[3:6])
    t = np.asarray(pose[:3]) + r @ CAM
    v, u = np.indices((800, 1280))
    ray = np.stack([(u - INTR.cx) / INTR.fx, (v - INTR.cy) / INTR.fy, np.ones(u.shape)], -1) @ r.T
    d = ((np.array([300., 100., 0.]) - t) @ n) / (ray @ n)
    if step is not None:
        d[:, step:] += 20.
    d = d + np.random.default_rng(0).normal(0, .1, d.shape)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = r, t
    if frame is not None:
        F = np.eye(4)
        F[:3, :3], F[:3, 3] = U.rot(*frame[3:6]), frame[:3]
        T = np.linalg.inv(F) @ T
    return SC.Shot(d.astype(np.float32), INTR, T, b"", blocked=blocked)


class PlaneTest(unittest.TestCase):
    POSE = (300., 100., 250., 180., 0., 0.)

    def setUp(self):
        p = patch.object(SM, "corrected_depth", lambda s: s.depth)
        p.start()
        self.addCleanup(p.stop)

    def off(self, a, b):
        return math.degrees(math.acos(min(1., float(np.dot(a, b)))))

    def test_normal_and_background(self):
        n = normal(2., -3.)
        for step in (None, 980):
            r = L.measure(shot_of(self.POSE, n, step=step), self.POSE[3:])
            self.assertLess(self.off(r["normal"], n), .03)
        with self.assertRaisesRegex(L.LevelError, "одной плоскости"):
            L.measure(shot_of(self.POSE, n, step=760), self.POSE[3:])

    def test_distance_and_blocked(self):
        with self.assertRaisesRegex(L.LevelError, "220–280"):
            L.measure(shot_of((300., 100., 400., 180., 0., 0.), normal(0, 0)), self.POSE[3:])
        with self.assertRaisesRegex(L.LevelError, "нет"):
            L.measure(shot_of(self.POSE, normal(0, 0), blocked="нет"), self.POSE[3:])

    def test_tilt_correction_sign_matches_map_slope(self):
        """Камера привязана с ошибкой: плоский стол выглядит наклонённым. Наклон карты sx, sy -> поправка её убирает."""
        ucs, rpy = [0., 0., 0., 0., 0., 30.], self.POSE[3:]
        sx, sy = -.0026, -.0058
        seen = U.rot(*ucs[3:]) @ np.array([-sx, -sy, 1.])
        r = L.measure(shot_of(self.POSE, seen / np.linalg.norm(seen)), rpy, L.tilt_vector((sx, sy), ucs, rpy))
        self.assertLess(self.off(r["normal"], [0, 0, 1.]), .03)

    def test_turn_and_clearance(self):
        n = normal(4., 2.)
        rpy, deg = L.turn_to((180., 0., 25.), [0, 0, -1.], n)
        self.assertAlmostEqual(deg, self.off(n, [0, 0, 1.]), places=6)
        cutter = U.rot(*rpy) @ U.rot(180., 0., 25.).T @ [0, 0, -1.]
        np.testing.assert_allclose(cutter, -n, atol=1e-9)
        up = np.array([0., 0., 1.])
        self.assertAlmostEqual(L.clearance((0, 0, 200.), (180., 0, 0), (180., 0, 0), up, np.zeros(3), [[0, 0, 110.]]), 90.)
        self.assertLess(min(L.clearance((0, 0, 200.), (180., 0, 0), (180., a, 0), up, np.zeros(3), [[-120., 0, 110.]])
                            for a in (8., -8.)), 90.)


class AlignTest(unittest.TestCase):
    def setUp(self):
        self.log = []
        self.arm = fakes.FakeArm()
        self.arm.p[:] = (300., 100., 250., 180., 0., 0.)
        self.m = Machine(self.arm, lambda t, level="info": self.log.append(t),
                         os.path.join(tempfile.mkdtemp(), "milling.json"))
        self.m.on_connect()
        self.n, self.a, self.tip = normal(2., -1.5), A.LevelAlign(), np.array([0., 0., 110.])
        for target, name, new in ((SM, "corrected_depth", lambda s: s.depth), (SM, "tip_flange", lambda: self.tip),
                                  (A.surface_camera, "capture", lambda f, p, c: shot_of(p, self.n, f)),
                                  (A, "SETTLE_S", .05)):
            p = patch.object(target, name, new)
            p.start()
            self.addCleanup(p.stop)

    def run_until(self, *phases, timeout=30.):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.m.tick()
            if self.a.busy:
                self.a.poll(self.m)
            if self.a.status["phase"] in phases:
                return self.a.status
            time.sleep(.01)
        self.fail(f"{self.a.status} {self.log[-3:]}")

    def measured(self):
        self.a.measure(self.m)
        return self.run_until("ready", "error", "done")

    def test_no_motion_before_confirmation_then_level(self):
        start = self.arm.p.copy()
        s = self.measured()
        self.assertEqual(s["phase"], "ready", s)
        self.assertAlmostEqual(s["deg"], 2.5, delta=.05)
        self.assertFalse(s["corrected"])
        np.testing.assert_array_equal(self.arm.p, start)
        self.m.points[0], self.m.point_poses[0] = [0., 0., 0.], list(start)
        self.m.part_frame()
        self.a.turn(self.m, s["rev"])
        self.assertIsNone(self.m.jog_rpy())                     # иначе джойстик вернул бы прежний угол
        self.assertEqual(self.m.points, [None] * 4)
        s = self.run_until("done", "error")
        self.assertEqual(s["phase"], "done", s)
        self.assertLess(s["deg"], .05)
        self.assertAlmostEqual(s["before"], 2.5, delta=.05)
        np.testing.assert_allclose(self.arm.p[:3], start[:3], atol=.05)
        np.testing.assert_allclose(self.m._cutter_dir(self.arm.p[3:6]), -self.n, atol=1e-3)

    def test_refusals(self):
        s = self.measured()
        with self.assertRaisesRegex(RuntimeError, "устарел"):
            self.a.turn(self.m, s["rev"] - 1)
        self.arm.p[0] += 2.
        with self.assertRaisesRegex(RuntimeError, "сдвинулась"):
            self.a.turn(self.m, s["rev"])
        self.assertIsNone(self.m.job)
        self.n = normal(12., 0.)
        self.assertIn("предел 10", self.measured()["error"])
        self.n, self.tip = normal(2., -1.5), np.array([0., 0., 240.])
        self.assertIn("Поднимите руку", self.measured()["error"])

    def test_moved_during_capture_and_stop(self):
        self.a.measure(self.m)
        self.arm.p[0] += 1.
        self.assertIn("сместилась", self.run_until("error")["error"])
        self.m._capture_thread.join(5.)
        self.a.measure(self.m)
        self.a.cancel("СТОП")
        self.assertEqual((self.a.busy, self.a.status["error"]), (False, "СТОП"))
        self.m._capture_thread.join(5.)
        s = self.measured()
        self.a.turn(self.m, s["rev"])
        self.m.stop("тест")
        self.a.cancel("СТОП")
        self.assertIsNone(self.m.job)
        self.assertFalse(self.a.busy)

    def test_wrist_singularity_refuses_turn(self):
        s = self.measured()
        self.arm.ik_j5 = lambda pose: 1.
        with self.assertRaisesRegex(RuntimeError, "недоступен"):
            self.a.turn(self.m, s["rev"])
        self.assertIsNone(self.m.job)

    def test_tilt_only_for_same_calibration(self):
        self.m._store["camera_tilt"] = dict(w=[0., -.005, .002], pair_id="a")
        with patch("rawshan.calib.to_base.camera_pair", return_value=(None, "a")):
            np.testing.assert_allclose(self.m.camera_tilt_vector(), [0., -.005, .002])
        with patch("rawshan.calib.to_base.camera_pair", return_value=(None, "b")):
            self.assertIsNone(self.m.camera_tilt_vector())

    def level_touches(self, rise=0.):
        rpy, _ = L.turn_to((180., 0., 0.), [0, 0, -1.], self.n)
        x = np.cross([0., 1., 0.], self.n)
        x /= np.linalg.norm(x)
        for k, p in enumerate((np.array([300., 100., 0.]), np.array([300., 100., 0.]) + 200. * x + rise * self.n), 1):
            self.arm.p[:] = (*p, *rpy)
            self.m.tick()
            self.m.command("ucs_point", n=k)

    def test_ucs_from_two_touches(self):
        self.m.surface_normal = dict(normal=self.n.tolist(), corrected=True)
        self.level_touches(rise=.8)                             # продавленное касание наклон не меняет
        self.m.command("ucs_camera")
        rot = U.rot(*self.m.ucs[3:6])
        np.testing.assert_allclose(rot[:, 2], self.n, atol=1e-5)
        self.assertAlmostEqual(U.to_ucs(self.m.ucs, self.m.points[1])[1], 0., delta=.01)
        self.assertAlmostEqual(U.to_ucs(self.m.ucs, self.m.points[1])[2], .8, delta=.01)
        self.assertEqual(self.m.points[2:], [None, None])
        self.assertLess(self.m.tool_to_part_deg, .02)
        self.assertEqual(self.m.surface_method, "scan")
        self.m.command("ucs_save", ucs="cam")
        self.m._invalidate_ucs()
        self.assertEqual(self.m.ucs_source, "touch")
        self.m.command("ucs_load", ucs="cam")
        self.assertEqual(self.m.snapshot()["ucs_source"], "camera")
        self.m.surface_method = "fast"
        with self.assertRaisesRegex(RuntimeError, "Сначала карта Z"):
            self.m._zcorr()

    def test_ucs_camera_refusals(self):
        self.level_touches()
        with self.assertRaisesRegex(RuntimeError, "снимите поверхность"):
            self.m.ucs_camera()
        self.m.surface_normal = dict(normal=self.n.tolist(), corrected=True)
        self.level_touches(rise=-4.)
        with self.assertRaisesRegex(RuntimeError, "от плоскости камеры"):
            self.m.ucs_camera()
        self.assertIsNone(self.m.ucs)


class TwoCornerScanTest(unittest.TestCase):
    """Карта без точек 3 и 4: высота по центру, проверка в трёх точках, резать до неё нельзя."""

    def test_map_and_verification(self):
        import test_milling_rescan as R
        t = R.SingleTouchTest()
        real = R.survey

        def two():
            s = real()
            s.corners = [*s.corners[:2], None, None]
            return s
        with patch.object(R, "survey", two):
            s = two()
            x, y = np.meshgrid(s.xe, s.ye)
            at = [(90., 70.)] + [(a, b) for b in (10., 40., 70.) for a in (10., 50., 90.)][:8]
            s.H = [-2. + t.TILT[0] * (x - a) + t.TILT[1] * (y - b) for a, b in at]
            s.poses = [(a, b, 150., 0., 0., 0.) for a, b in at]
            s.solve()
            a, b = SM.control_targets(s)[4]
            s.control, s.control_count = [[a, b, 0.]], 1
            s.solve()
        self.assertFalse(s.error)
        self.assertTrue(s.need_verify)
        s.snapshot()
        self.assertLess(float(np.max(np.abs(s.candidate.z))), .02)
        r = s.verify([[*q, 0.] for q in SM.verify_targets(s, 3)])
        self.assertTrue(r["passed"])
        self.assertFalse(s.need_verify)


if __name__ == "__main__":
    unittest.main()
