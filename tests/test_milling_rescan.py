"""Досъёмка и независимый контроль без камеры и контроллера."""
import json
import unittest
from unittest.mock import patch

import numpy as np

import test_milling_scan as fixture
from rawshan.processes.milling import gcode, scan_map as SM, surface_camera, ucs as U


def survey():
    s = SM.ScanSurvey(gcode.parse(fixture.BIG), "abc", [0., 0., 0.],
                      [[0., 0., 0.], [100., 0., 0.], [0., 80., 0.], [100., 80., 0.]],
                      [0.] * 6, [0.] * 3, np.zeros(3))
    s.H = [np.zeros((len(s.ye), len(s.xe))) for _ in range(2)]
    s.fp = (np.array([10., 10.]), np.array([90., 70.]))
    s.start_pose = [50., 40., 150., 0., 0., 0.]
    s.solve()
    return s


def controls(s):
    s.control = [[x, y, s.candidate(x, y)] for x, y in SM.control_targets(s)]
    s.solve()


def capture_gap(ucs, pose, cancel):
    """Одно и то же непокрытое место в середине длинного G1 на всех кадрах."""
    x, y, _ = U.to_ucs(ucs, pose[:3])
    shot = fixture.FakeShot(x, y)
    v, u = np.indices(shot.depth.shape)
    shot.depth[np.hypot(x + u - 40 - 45, y + v - 30 - 5) < 8] = 0
    return shot


class QualityTest(unittest.TestCase):
    """Строгий режим: любой спорный узел блокирует карту (механика пересъёмки). Допуск одиночных узлов --
    test_milling_scan_flat.py."""

    @classmethod
    def setUpClass(cls):
        cls._strict = patch.multiple(SM, CONFLICT_SHARE=0.0, ROBUST_SPREAD=False)
        cls._strict.start()

    @classmethod
    def tearDownClass(cls):
        cls._strict.stop()

    def test_only_unneeded_edge_nodes_may_be_filled(self):
        # A long stroke 5 mm from the bottom. Y0 lies in its 8 mm band but has zero
        # interpolation weight. Y5 contributes to the actual cut and cannot be guessed.
        prog = gcode.parse("G0 Z5\nG0 X0 Y5\nG1 Z-0.2 F200\nG1 X100\nG0 Z5\nG0 Y80")
        s = SM.ScanSurvey(prog, "edge", [0.]*3, survey().corners, [0.]*6, [0.]*3, np.zeros(3))
        s.H = [np.zeros((len(s.ye), len(s.xe))) for _ in range(2)]
        for h in s.H:
            s._crop(h)[0,10] = np.nan
        s.solve()
        self.assertIsNotNone(s.candidate, s.error)
        self.assertEqual(s.quality["edge_missing"], 1)
        self.assertLess(s.quality["coverage"], 100)
        for h in s.H:
            s._crop(h)[1,10] = np.nan
        s.solve()
        self.assertIsNone(s.candidate)
        self.assertEqual(s.quality["weak"], 1)

    def test_offset_is_consistent_for_field_of_view_and_depth(self):
        s = SM.ScanSurvey(gcode.parse(fixture.BIG), "offset", [0.]*3, survey().corners,
                          [0.]*6, [0.]*3, np.array([21., -13., 0.]))
        shot = fixture.FakeShot(71., 27.)
        raw = SM.footprint(shot)
        with patch.object(s, "_save"):
            s.add_shot(shot, [50.,40.,150.,0.,0.,0.])
        np.testing.assert_allclose(s.fp, np.asarray(raw) - s.offset[:2])
        self.assertTrue(np.isfinite(s._crop(s.H[0])[8,10]))

    def test_long_lines_not_rapid_bridges(self):
        prog = gcode.parse("G0 Z5\nG1 X100 F200\nG0 Y80\nG1 X0")
        band = SM.Q.path_mask(prog, [10, 20, 0], np.arange(10, 111, 5), np.arange(20, 101, 5), 8)
        self.assertTrue(band[0, 10] and band[-1, 10])
        self.assertFalse(band[8, -1])
        self.assertFalse(band[8, 10])

    def test_two_holes_only_at_cut_require_extra_frames(self):
        s = survey()
        self.assertFalse(s.error)
        for h in s.H:
            s._crop(h)[7:10, 8:12] = np.nan
        s.solve()
        self.assertIsNotNone(s.candidate)  # центр далеко от траектории
        for h in s.H:
            s._crop(h)[0, 10] = np.nan
            s._crop(h)[-1, 10] = np.nan
        s.solve()
        q = s.snapshot()["scan"]["quality"]
        self.assertEqual(q["weak"], 2)
        self.assertEqual(len(q["zones"]), 2)
        self.assertEqual(len(s.plan_stops(rescan=True)), 2)
        self.assertIsNone(s.candidate)
        self.assertTrue(q["can_rescan"])
        self.assertFalse(q["can_control"])
        json.dumps(s.snapshot(), allow_nan=False)
        s.extra_rounds = SM.EXTRA_ROUNDS
        s.solve()
        self.assertFalse(s.quality["can_rescan"])

    def test_inconsistent_frames_do_not_offer_supplement(self):
        s = survey()
        s._crop(s.H[0])[0, 12] = .7
        s._crop(s.H[0])[0, 10] = np.nan
        s._crop(s.H[1])[0, 10] = np.nan
        s.solve()
        self.assertEqual(s.quality["conflict"], 1)
        self.assertEqual(s.quality["state"], "blocked")
        self.assertFalse(s.quality["can_rescan"])
        self.assertIsNone(s.candidate)
        self.assertFalse(s.result)
        with self.assertRaises(RuntimeError):
            s.plan_stops(rescan=True)
        s = survey()
        s.H[0][:, :12] = np.nan
        s.H[1][:, 12:] = np.nan
        s.solve()
        self.assertIsNone(s.candidate)
        self.assertIn("не связаны", s.error)
        s = survey()
        s.H[1] += 3.1
        s.solve()
        self.assertIn("расходятся по Z", s.error)

    def test_unequal_pitches_for_corner(self):
        xs, ys = np.arange(30)*4., np.arange(30)*5.
        z = np.arange(900).reshape(30, 30)
        self.assertEqual(SM.map_at(z, xs, ys, 40, 100, reach=0), (z[20, 10], 0))

    def test_independent_check_latches_failure(self):
        s = survey()
        with self.assertRaises(RuntimeError):
            SM.verify_targets(s)
        controls(s)
        self.assertFalse(s.error)
        for count in (True, 0, 4, 1.5):
            with self.assertRaises(RuntimeError):
                SM.verify_targets(s, count)
        targets = SM.verify_targets(s)
        original = s.candidate
        self.assertEqual(len(targets), 3)
        for x, y in targets:
            self.assertTrue(3 < x < 97 and 3 < y < 77)
            self.assertGreaterEqual(min(np.hypot(x-a, y-b) for a, b, _ in s.control+s.corners), SM.STEP)
        r = s.verify([[x, y, dz] for (x, y), dz in zip(targets, (0., .05, -.05))])
        self.assertTrue(r["passed"])
        self.assertEqual((r["max_abs"], r["bias"], r["rms"]), (.05, 0., .0408))
        self.assertIs(s.candidate, original)
        self.assertEqual(len(s.control), 5)
        r = s.verify([[*targets[0], -.10001]])
        self.assertFalse(r["passed"])
        self.assertIsNone(s.candidate)
        self.assertFalse(s.quality["eligible_verify"])
        s.solve()
        self.assertFalse(s.verification["passed"])
        self.assertIsNone(s.candidate)
        self.assertTrue(s.quality["can_control"])

    def test_independent_cannot_reuse_fitting_touch_or_invalid_z(self):
        for bad in ([3., 3., 0.], [1., 9., float("nan")]):
            s = survey()
            controls(s)
            with self.assertRaises(RuntimeError):
                s.verify([bad])
            self.assertIsNone(s.candidate)


class SingleTouchTest(unittest.TestCase):
    """Одно касание в центре: высота -- по нему, наклон камеры -- по сдвигам кадров, углы UCS не влияют
    (2026-12-22: углы продавливались на 1-2 мм)."""
    TILT = (-.0026, -.0056)

    def scan(self, corner=0., noise=0., frames=9, touch=True):
        s = survey()
        x, y = np.meshgrid(s.xe, s.ye)
        self.shape = lambda a, b: .2*np.sin(np.asarray(a)/20)*np.sin(np.asarray(b)/20)
        at = [(90., 70.)] + [(a, b) for b in (10., 40., 70.) for a in (10., 50., 90.)][:frames - 1]
        rng = np.random.default_rng(3)
        s.H, s.poses = [], []
        for a, b in at:                          # кадр наклонён вокруг своей точки
            s.H.append(self.shape(x, y) - 2. + self.TILT[0]*(x-a) + self.TILT[1]*(y-b) + rng.normal(0, 1)*noise)
            s.poses.append((a, b, 150., 0., 0., 0.))
        s.corners = [[a, b, float(self.shape(a, b))] for a, b in ((0., 0.), (100., 0.), (0., 80.), (100., 80.))]
        s.corners[1][2] += corner
        s.solve()
        if touch:
            a, b = SM.control_targets(s)[4]
            s.control, s.control_count = [[a, b, float(self.shape(a, b))]], 1
            s.solve()
        return s

    def error(self, s):
        x, y = np.meshgrid(s.x, s.y)
        return float(np.max(np.abs(np.asarray(s.candidate.z) - self.shape(x, y))))

    def test_tilt_from_frames_even_with_pressed_corner(self):
        for corner in (0., -1.5):
            s = self.scan(corner)
            self.assertFalse(s.error)
            np.testing.assert_allclose(s.camera_tilt, self.TILT, atol=1e-5)
            self.assertLess(self.error(s), .02)
            self.assertEqual(any("Угол UCS 2" in n for n in s.result["notes"]), corner != 0.)

    def test_apply_only_after_three_point_check(self):
        s = self.scan()
        self.assertTrue(s.need_verify)
        self.assertTrue(s.snapshot()["scan"]["need_verify"])
        for count, need in ((1, True), (3, False)):
            r = s.verify([[*q, float(self.shape(*q))] for q in SM.verify_targets(s, count)])
            self.assertTrue(r["passed"])
            self.assertEqual(s.need_verify, need)
        r = s.verify([[*q, float(self.shape(*q)) - .2] for q in SM.verify_targets(s, 3)])
        self.assertFalse(r["passed"])
        self.assertTrue(s.need_verify)
        self.assertIsNone(s.candidate)

    def test_foreign_ucs_and_unreliable_tilt_are_rejected(self):
        s = self.scan(corner=-4.)
        self.assertIn("Угол UCS 2", s.error)
        self.assertIsNone(s.candidate)
        for bad in (dict(noise=.4), dict(frames=5)):
            s = self.scan(**bad)
            self.assertIsNone(s.camera_tilt)
            self.assertIsNone(s.candidate)
            self.assertIn("наклон камеры", s.error)

    def test_five_touches_do_not_need_extra_check(self):
        s = survey()
        controls(s)
        self.assertFalse(s.error)
        self.assertFalse(s.need_verify)


class TourTest(unittest.TestCase):
    """Строгий режим: любой спорный узел блокирует карту (механика пересъёмки). Допуск одиночных узлов --
    test_milling_scan_flat.py."""

    @classmethod
    def setUpClass(cls):
        cls._strict = patch.multiple(SM, CONFLICT_SHARE=0.0, ROBUST_SPREAD=False)
        cls._strict.start()

    @classmethod
    def tearDownClass(cls):
        cls._strict.stop()

    def setUp(self):
        self.t = fixture.ScanTest()
        self.t.setUp()
        self.addCleanup(self.t.doCleanups)
        self.m = self.t.m

    def test_automatic_tilt_then_one_supplement(self):
        t = self.t
        home = t.auto_scan(capture_gap)
        s = self.m.survey
        before = list(s.shots)
        self.assertEqual(s.quality["state"], "rescan", s.error)
        self.assertGreater(s.quality["weak"], 0)
        self.assertLess(s.quality["coverage"], 100)
        with self.assertRaises(RuntimeError):
            t.cmd("apply")
        with self.assertRaises(RuntimeError):
            t.cmd("control")
        moved = len(t.arm.moves)
        t.cmd("rescan", clearance=20)
        g = self.m.guide
        self.assertEqual(len(t.arm.moves), moved)
        self.assertTrue(g.snapshot()["rescan"])
        self.assertEqual([k for k, _ in g.stops], ["tilt", "frame", "back", "home"])
        with patch.object(surface_camera, "capture", side_effect=t.capture(0)):
            t.cmd("start", owner=t.owner)
            t.pump_guide()
        self.assertFalse(s.error, self.m.surface_notice)
        self.assertEqual(s.views, len(before) + 1)
        self.assertEqual(s.shots[:-1], before)
        self.assertEqual(s.quality["coverage"], 100.)
        self.assertEqual(s.quality["state"], "ok")
        self.assertFalse(s.quality["can_rescan"])
        self.assertIsNone(s.grid)
        np.testing.assert_allclose(t.arm.p, home)
        with self.assertRaises(RuntimeError):
            t.cmd("rescan", clearance=20)

    def test_discard_plan_preserves_shots_but_stop_during_motion_rejects(self):
        t = self.t
        t.auto_scan(capture_gap)
        s = self.m.survey
        frames = s.views
        t.cmd("rescan", clearance=20)
        rev = self.m.surface_rev
        t.cmd("discard")
        self.assertIsNone(self.m.guide)
        self.assertEqual(s.views, frames)
        with self.assertRaises(RuntimeError):
            self.m.command("surface_start", rev=rev, owner=t.owner)
        t.cmd("rescan", clearance=20)
        t.cmd("start", owner=t.owner)
        with self.assertRaises(RuntimeError):
            t.cmd("discard")
        self.m.stop()
        s.solve()
        self.assertIsNone(s.candidate)
        self.assertEqual(s.quality["state"], "blocked")
        self.assertFalse(s.quality["can_rescan"])
        self.assertIn("прерван", s.error)

    def test_rescan_no_progress_stops(self):
        t = self.t
        t.go_start()
        with patch.object(t, "capture", return_value=capture_gap):
            s = t.run_scan()
        t.cmd("rescan", clearance=20)
        self.assertEqual([k for k, _ in self.m.guide.stops], ["frame", "back"])
        with patch.object(surface_camera, "capture", side_effect=capture_gap):
            t.cmd("start", owner=t.owner)
            t.pump_guide()
        self.assertIsNone(s.candidate)
        self.assertFalse(s.quality["can_rescan"])
        self.assertEqual(s.quality["state"], "blocked")

    def test_wrong_pose_calibration_and_unreachable(self):
        t = self.t
        home = t.auto_scan(capture_gap)
        t.arm.p[1] += 1
        with self.assertRaisesRegex(RuntimeError, "Поза"):
            t.cmd("rescan", clearance=20)
        t.arm.p[:] = home
        with patch.object(SM, "tip_flange", return_value=np.ones(3)):
            with self.assertRaisesRegex(RuntimeError, "привязка"):
                t.cmd("rescan", clearance=20)
        with patch.object(t.arm, "inverse_kin", return_value=None):
            with self.assertRaisesRegex(RuntimeError, "достижима"):
                t.cmd("rescan", clearance=20)
        t.cmd("rescan", clearance=20)
        t.arm.p[1] += 1
        with self.assertRaisesRegex(RuntimeError, "Поза"):
            t.cmd("start", owner=t.owner)

    def test_single_touch_tour_goes_to_centre_only(self):
        t = self.t
        t.go_start()
        s = t.run_scan()
        controls(s)
        z = s.candidate
        with patch.object(SM, "frame_tilt", return_value=None):
            s.solve()
            with self.assertRaisesRegex(RuntimeError, "наклон камеры"):
                t.cmd("adaptive", clearance=20, count=1)
        patcher = patch.object(SM.ScanSurvey, "camera_tilt", property(lambda _: (0., 0.), lambda *_: None), create=True)
        patcher.start()
        self.addCleanup(patcher.stop)
        t.cmd("adaptive", clearance=20, count=1)
        self.assertEqual(len(self.m.guide.stops), 1)
        x, y = self.m.guide.stops[0][1][:2]
        self.assertLess(np.hypot(*(np.array([x, y]) - (s.path.min(axis=0) + s.path.max(axis=0)) / 2)), 11)
        t.cmd("start", owner=t.owner)
        t.pump_guide_until_wait()
        g = self.m.guide
        t.arm.p[:3] = U.from_ucs(self.m.ucs, [x, y, z(x, y)])
        g.expected = tuple(t.arm.p)
        g.heartbeat(t.owner)
        t.cmd("next", owner=t.owner)
        t.pump_guide()
        self.assertFalse(s.error)
        self.assertEqual(len(s.control), 1)
        self.assertTrue(s.quality["eligible_verify"])
        with self.assertRaisesRegex(RuntimeError, "3 точках"):
            t.cmd("apply")

    def test_verify_motion_then_abort_a_repeat(self):
        t = self.t
        t.go_start()
        s = t.run_scan()
        controls(s)
        original = s.candidate
        t.cmd("verify", clearance=20, count=2)
        self.assertTrue(self.m.guide.snapshot()["verify"])
        t.cmd("start", owner=t.owner)
        self.assertIsNone(s.candidate)
        for _ in range(2):
            t.pump_guide_until_wait()
            g = self.m.guide
            x, y = g._contact(self.m)[0]
            # Фикстура имитирует выполненный оператором подвод к известной поверхности.
            t.arm.p[:3] = U.from_ucs(self.m.ucs, [x, y, original(x, y) + .015])
            g.expected = tuple(t.arm.p)
            g.heartbeat(t.owner)
            t.cmd("next", owner=t.owner)
        t.pump_guide()
        self.assertEqual(s.verification["max_abs"], .015)
        self.assertTrue(s.verification["passed"])
        self.assertIs(s.candidate, original)
        self.assertEqual(len(s.control), 5)
        t.cmd("verify", clearance=20, count=2)
        t.cmd("start", owner=t.owner)
        self.m.stop()
        self.assertIsNone(s.verification)
        self.assertIsNone(s.candidate)
        s.solve()
        with self.assertRaises(RuntimeError):
            t.cmd("apply")
        t.cmd("control", clearance=20)
        self.assertEqual(len(self.m.guide.stops), 5)


if __name__ == "__main__":
    unittest.main()
