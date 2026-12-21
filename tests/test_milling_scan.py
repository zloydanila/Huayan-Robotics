"""Карта Z сканом камерой (scan_map): план кадров, сшивка, подгонка к касаниям UCS, объезд без робота и камеры."""
import tempfile
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

import test_milling_machine as fixture
from rawshan.processes.milling import guided, scan_map as SM, surface_camera, ucs as U
from rawshan.processes.milling import programs as P

BIG = "G21 G90\nG0 Z5\nG0 X0 Y0\nG1 Z-1 F600\nG1 X100\nY80\nX0\nY0\nG0 Z5\nM30\n"


def surface(x, y):
    """Истинная поверхность в осях UCS: наклон (как от погрешности hand-eye) + бугор 0,8 мм в середине."""
    return 0.3 + 0.004 * x - 0.003 * y + 0.8 * np.exp(-((x - 50) ** 2 + (y - 40) ** 2) / 400)


class FakeShot:
    """Кадр 80 x 60 мм, 1 пиксель = 1 мм, центр -- под фланцем. bias -- ошибка кадра по Z (сшивка её убирает)."""

    def __init__(self, cx, cy, bias=0.0, blocked=""):
        self.depth = np.full((60, 80), 250.0, np.float32)
        self.cx, self.cy, self.bias = cx, cy, bias
        self.intr = SimpleNamespace(width=80, height=60, fx=250., fy=250., cx=40., cy=30.)
        self.R, self.t = np.eye(3), np.zeros(3)
        self.info, self.blocked = "ИК 24/24 · глубина 24/24", blocked

    def _project(self, u, v, d):
        x = self.cx + (np.asarray(u, float) - 40)
        y = self.cy + (np.asarray(v, float) - 30)
        return np.c_[x, y, surface(x, y) + self.bias]


class PureTest(unittest.TestCase):
    def test_rectangular_grid_uses_both_pitches_at_actual_contact(self):
        x, y = np.linspace(0, 205, 42), np.linspace(0, 292, 60)
        z = x[None, :] * .002 + y[:, None] * .012
        h, _ = SM.map_at(z, x, y, 13.123, 288.871)
        self.assertAlmostEqual(h, 13.123 * .002 + 288.871 * .012)
        z[-1, 2] = np.nan
        self.assertIsNone(SM.map_at(z, x, y, 13.123, 288.871)[0])
        self.assertIsNone(SM.map_at(z, x, y, -20, 0)[0])
        self.assertAlmostEqual(SM.map_at(z, x, y, 15, 292)[0], .03 + 292 * .012)

    def test_stitch_rejects_disconnected_maps_and_inconsistent_overlaps(self):
        a = np.full((10, 10), np.nan)
        b = a.copy()
        a[:, :5], b[:, 5:] = 0., 0.
        with self.assertRaisesRegex(RuntimeError, "перекрытия"):
            SM.check_overlaps([a, b], *SM.stitch([a, b]))
        a[:] = 0.
        b[:, :5] = 2.
        with self.assertRaisesRegex(RuntimeError, "после сшивки"):
            SM.check_overlaps([a, b], *SM.stitch([a, b]))

    def test_long_spans_need_real_data_even_between_endpoints(self):
        from rawshan.processes.milling.gcode import parse
        path = SM.cut_path(parse(BIG), [0., 0., 0.])
        self.assertIn([50., 0.], path.tolist())
        self.assertNotIn([50., 40.], path.tolist())
        x, y = np.arange(0, 101, 5.), np.arange(0, 81, 5.)
        z = np.zeros((len(y), len(x)))
        z[:5, 6:15] = np.nan
        _, bad, _ = SM.fill(z, x, y, path)
        self.assertGreater(bad, 0)

    def test_small_crown_with_off_target_start(self):
        from rawshan.processes.milling.gcode import parse
        prog = parse(BIG.replace("X100", "X35.145").replace("Y80", "Y32.399"))
        corners = [[x, y, 0.] for y in (0., 35.41) for x in (0., 38.11)]
        s = SM.ScanSurvey(prog, "crown", [0.]*3, corners, [0.]*6, [0.]*3, np.zeros(3))
        s.fp = (np.array([-190., -40.]), np.array([-10., 80.]))
        s.start_pose = [-100., 20., 150., 0., 0., 0.]
        blank = np.full((len(s.ye), len(s.xe)), np.nan)
        s.H = [blank]
        s._merge()
        stops = s.plan_stops()
        self.assertEqual(len(stops), 2)
        first, last = (np.array(p) for _, p in stops)
        np.testing.assert_allclose(last, [35.145/2, 32.399/2, 150.])
        self.assertAlmostEqual(np.linalg.norm(first - last), 8.)
        self.assertAlmostEqual(np.linalg.norm(first - s.start_pose[:3]) + 8.,
                               np.linalg.norm(last - s.start_pose[:3]))
        s.H.append(np.zeros_like(blank))
        s.solve()
        self.assertIn("не связаны", s.error)
        self.assertIsNone(s.candidate)
        self.assertEqual(s.quality["stitch"]["frame_nodes"], [0, 72])
        s.H.append(np.full_like(blank, .1))
        s.solve()
        self.assertTrue(s.quality["stitch"]["connected"])
        self.assertEqual(s.quality["single"], 0)
        self.assertIsNotNone(s.candidate, s.error)

    def test_plan_skips_frames_without_path(self):
        path = np.array([[x, 10.0] for x in np.linspace(0, 200, 50)])
        fp = (np.array([0., 0.]), np.array([80., 60.]))
        all_ = SM.plan_centers(np.array([0., 0.]), np.array([200., 200.]), fp, None)
        kept = SM.plan_centers(np.array([0., 0.]), np.array([200., 200.]), fp, path)
        self.assertLess(len(kept), len(all_))
        self.assertTrue(all(abs(c[1] - 10) <= 0.4 * 60 for c in kept))

    def test_stitch_and_fit(self):
        Z = np.zeros((10, 10))
        H = [Z.copy(), Z + 0.5, Z - 0.3]
        H[1][:, :3] = np.nan
        dz, pairs = SM.stitch(H)
        np.testing.assert_allclose(dz, [0, -0.5, 0.3], atol=1e-6)
        self.assertEqual(len(pairs), 3)
        pl = SM.fit_plane([(0, 0, 1.0), (100, 0, 2.0), (0, 50, 0.5), (100, 50, 1.5)])
        np.testing.assert_allclose(pl, [1.0, 0.01, -0.01], atol=1e-9)

    def test_fill_refuses_holes_on_the_path(self):
        xs, ys = np.arange(0, 100, 5.), np.arange(0, 60, 5.)
        Z = np.zeros((len(ys), len(xs)))
        Z[:, 12:] = np.nan                                 # x >= 60 -- нет данных
        far = np.array([[10., 10.], [20., 30.]])
        out, bad, _ = SM.fill(Z, xs, ys, far)
        self.assertEqual(bad, 0)
        self.assertTrue(np.isfinite(out).all())
        _, bad, dist = SM.fill(Z, xs, ys, np.array([[95., 30.]]))
        self.assertGreater(bad, 0)
        self.assertGreater(dist, SM.FILL_REACH)


class ScanTest(unittest.TestCase):
    def setUp(self):
        self.t = fixture.MachineTest()
        self.t.setUp()
        self.addCleanup(self.t.tearDown)
        P.save("big.nc", BIG)
        self.t.wall(0.)
        self.arm, self.m = self.t.arm, self.t.m
        self.m.open_program("big.nc")
        self.owner = 41
        self.arm.move_to_pose = self.move
        for p in (patch.object(guided, "SETTLE", 0), patch.object(SM, "OUT", tempfile.mkdtemp()),
                  patch.object(SM, "tip_flange", return_value=np.zeros(3))):
            p.start()
            self.addCleanup(p.stop)

    def move(self, pose, speed_mm_s, acc_mm_s2, radius_mm):
        self.assertEqual(radius_mm, 0)
        self.assertLessEqual(speed_mm_s, 40)
        self.arm.moves.append(tuple(pose))
        self.arm.p[:] = pose

    def cmd(self, name, **args):
        self.m.command("surface_" + name, rev=self.m.surface_rev, **args)

    def capture(self, bias_per_shot=0.2):
        n = [0]

        def cap(ucs, pose, cancel):
            x, y, _ = U.to_ucs(ucs, pose[:3])
            n[0] += 1
            return FakeShot(x, y, bias=bias_per_shot * ((n[0] - 1) % 12))
        return cap

    def go_start(self, rpy=(0, 90, 0)):
        # Фланец над серединой программы, 150 мм от стены (+Z UCS = -X базы, +Y UCS = +Z базы).
        self.arm.p[:] = (*U.from_ucs(self.m.ucs, [50, 40, 150]), *rpy)
        self.m.tick()

    def run_scan(self):
        self.cmd("mode", mode="scan")
        with patch.object(surface_camera, "capture", side_effect=self.capture()):
            self.cmd("scan")
            self.assertTrue(self.t.ticks(lambda: self.m.scanning is None, 3))
            self.assertEqual(self.m.survey.views, 1, self.m.surface_notice)
            self.cmd("plan", clearance=20)
            frames = [s for s in self.m.guide.stops if s[0] == "frame"]
            self.assertGreater(len(frames), 1)
            self.assertEqual(self.m.guide.stops[-1][0], "orient")
            for _, xyz in frames:
                self.assertAlmostEqual(xyz[2], 150, places=6)       # только сдвиги на высоте кадра 0
            self.cmd("start", owner=self.owner)
            for _ in range(2000):
                g = self.m.guide
                if not g:
                    break
                g.heartbeat(self.owner)
                self.m.tick()
                if self.m.scanning:
                    time.sleep(.002)
        self.assertIsNone(self.m.guide, self.m.surface_notice)
        return self.m.survey

    def test_scan_fit_and_apply(self):
        self.go_start()
        s = self.run_scan()
        self.assertEqual(s.error, "")
        self.assertIsNotNone(s.candidate)
        r = s.result
        self.assertEqual(len([t for t in r["touches"] if t["raw"] is not None]), 4)
        self.assertLess(r["loo"], 0.05)
        for x, y in ((50, 40), (20, 60), (90, 10)):                  # карта = бугор без наклона
            bump = 0.8 * np.exp(-((x - 50) ** 2 + (y - 40) ** 2) / 400)
            self.assertAlmostEqual(s.candidate(x, y), bump, delta=0.05)
        np.testing.assert_allclose(self.arm.p[:3], U.from_ucs(self.m.ucs, [50, 40, 150]), atol=1e-6)
        self.cmd("apply", reset_z=1)
        self.assertIs(self.m._zcorr(), s.grid)
        self.assertTrue(self.m.snapshot()["surface"]["ready"])

    def test_control_touches_bend_map_through_them(self):
        """Камера не видит прогиб листа 0,4 мм -- контрольные касания (4 угла рисунка + центр) его вносят."""
        self.go_start()
        s = self.run_scan()
        self.assertEqual(s.error, "")

        def true_z(x, y):                    # физическая поверхность: бугор (видит камера) + прогиб (не видит)
            return 0.8 * np.exp(-((x - 50) ** 2 + (y - 40) ** 2) / 400) - 0.4 * (1 - ((x - 50) / 50) ** 2)

        def move(pose, speed_mm_s, acc_mm_s2, radius_mm):
            p = U.to_ucs(self.m.ucs, pose[:3])
            p[2] = max(p[2], true_z(p[0], p[1]))                    # упёрлись в лист
            self.arm.p[:] = (*U.from_ucs(self.m.ucs, p), *pose[3:6])
        self.arm.move_to_pose = move
        self.arm.stop = lambda: None
        self.cmd("control", clearance=20)
        g = self.m.guide
        self.assertEqual(len(g.stops), 5)
        np.testing.assert_allclose(g.stops[-1][1][:2], [50, 40])     # центр рисунка
        self.cmd("start", owner=self.owner)
        for _ in range(5):
            self.pump_guide_until_wait()
            g.heartbeat(self.owner)
            self.m.command("surface_hold", rev=self.m.surface_rev, owner=self.owner, dir="z-", speed=10)
            self.m.command("surface_release", rev=0, owner=self.owner)
            g.sent -= 1
            self.m.tick()
            g.stopped_at = getattr(g, "stopped_at", 0) - 1
            self.m.tick()
            self.assertEqual(g.phase, "wait")
            self.cmd("next", owner=self.owner)
        self.pump_guide()
        self.assertEqual(s.error, "", s.error)
        self.assertEqual(s.result["control"], 5)
        self.assertIsNone(s.grid)
        for x, y in g.stops and [q[1][:2] for q in g.stops]:
            self.assertAlmostEqual(s.candidate(x, y), true_z(x, y), delta=0.03)
        self.assertAlmostEqual(s.candidate(25, 60), true_z(25, 60), delta=0.12)   # между касаниями
        self.assertTrue(any("проходит через все" in n for n in s.result["notes"]))

    def pump_guide_until_wait(self):
        for _ in range(3000):
            g = self.m.guide
            if g.phase == "wait":
                return
            g.heartbeat(self.owner)
            self.m.tick()
        self.fail(self.m.snapshot()["surface"])

    def test_tilted_camera_returns_to_cutter_orientation(self):
        self.go_start(rpy=(0, 78, 0))                               # 12° против засвета
        s = self.run_scan()
        self.assertEqual(s.error, "")
        self.assertLess(U.axis_angle_deg(self.arm.p, (0, 0, 0, *self.m.fixed_rpy)), .05)
        self.m._working_pose()                                      # фрезеровка снова принимает позу

    def test_too_much_tilt_and_dark_first_frame(self):
        self.go_start(rpy=(0, 60, 0))
        self.cmd("mode", mode="scan")
        with self.assertRaisesRegex(RuntimeError, "наклонена"):
            self.cmd("scan")
        self.go_start()
        dark = FakeShot(50, 40)
        dark.depth[:] = 0
        dark.depth[:5, :5] = 250
        with patch.object(surface_camera, "capture", return_value=dark):
            self.cmd("scan")
            self.assertTrue(self.t.ticks(lambda: self.m.scanning is None, 3))
        self.assertEqual(self.m.survey.views, 0)
        self.assertIn("мало глубины", self.m.surface_notice)
        with self.assertRaises(RuntimeError):
            self.cmd("plan", clearance=20)

    def pump_guide(self):
        for _ in range(3000):
            g = self.m.guide
            if not g:
                return
            g.heartbeat(self.owner)
            self.m.tick()
            if self.m.scanning:
                time.sleep(.002)
        self.fail(self.m.snapshot()["surface"])

    def auto_scan(self, capture):
        self.go_start()
        home = list(self.arm.p)
        look = U.from_ucs(self.m.ucs, [50, 40, 0])
        with patch.object(SM, "look_point", return_value=np.array(look)):
            self.cmd("mode", mode="scan")
            self.cmd("plan", clearance=20)                           # без кадра 0: наклон -> кадр 0 -> план
        self.assertEqual([q[0] for q in self.m.guide.stops], ["tilt", "frame0"])
        self.assertTrue(self.m.guide.auto)
        with patch.object(surface_camera, "capture", side_effect=capture):
            self.cmd("start", owner=self.owner)
            self.pump_guide()
        return home

    def test_small_initial_tilt_returns_to_ucs_then_five_controls(self):
        self.go_start(rpy=(0, 89., 0))
        look = U.from_ucs(self.m.ucs, [50, 40, 0])
        with patch.object(SM, "look_point", return_value=np.array(look)), \
                patch.object(surface_camera, "capture", side_effect=self.capture(.01)):
            self.cmd("mode", mode="scan")
            self.cmd("plan", clearance=20)
            self.cmd("start", owner=self.owner)
            self.pump_guide()
        self.assertEqual(self.m.surface_notice, "")
        self.m._working_pose()
        self.cmd("control", clearance=20)
        self.assertEqual(len(self.m.guide.stops), 5)

    def test_cancel_control_never_reuses_previous_grid(self):
        self.go_start()
        s = self.run_scan()
        self.cmd("apply", reset_z=1)
        self.cmd("control", clearance=20)
        self.cmd("start", owner=self.owner)
        self.m.command("stop")
        self.assertIsNone(s.candidate)
        self.assertIsNone(s.grid)
        self.assertFalse(s.result)
        self.assertTrue(s.snapshot()["scan"]["can_control"])
        with self.assertRaisesRegex(RuntimeError, "примените"):
            self.m._zcorr()

    def test_rejected_controls_keep_actual_measurements_without_applying(self):
        self.go_start()
        s = self.run_scan()
        s.corners[1:] = [None] * 3
        s.control = [[x, y, s.candidate(x, y)] for x, y in SM.control_targets(s)]
        s.control[-1][2] += 4.
        s.solve()
        self.assertIsNone(s.candidate)
        self.assertFalse(s.result)
        self.assertIn("при исключении точки", s.error)
        q = s.snapshot()["scan"]["quality"]
        rows = q["failed_touches"]
        self.assertEqual(len(rows), 6)
        self.assertAlmostEqual(rows[-1]["z"], s.control[-1][2])
        self.assertAlmostEqual(rows[-1]["map_z"] - rows[-1]["z"], rows[-1]["raw"])
        self.assertAlmostEqual(rows[-1]["loo"], -4, delta=.05)
        self.assertTrue(q["can_control"])
        s.control[-1][2] -= 4.
        s.solve()
        self.assertIsNotNone(s.candidate, s.error)
        self.assertNotIn("failed_touches", s.snapshot()["scan"]["quality"])

    def test_missing_ucs_support_can_be_recovered_with_controls(self):
        self.go_start()
        s = self.run_scan()
        s.corners[-1] = None
        s.solve()
        self.assertIsNone(s.candidate)
        self.assertIn("Касаний с данными 3", s.error)
        self.cmd("control", clearance=20)
        self.assertEqual(len(self.m.guide.stops), 5)
        s.control = [[10., 10., 0.]] * 4
        s.solve()
        self.assertIn("все пять", s.error)
        self.assertIsNone(s.candidate)

    def test_planner_translates_footprint_into_cut_coordinates(self):
        self.go_start()
        self.cmd("mode", mode="scan")
        s = self.m.survey
        s.offset[:2] = [-12.7, 54.7]
        shot = FakeShot(50., 40.)
        raw = SM.footprint(shot)
        s.add_shot(shot, self.arm.p)
        np.testing.assert_allclose(s.fp, np.asarray(raw) - s.offset[:2])
        stops = s.plan_stops()
        centers = np.array([p[:2] for _, p in stops]) - [50, 40] + np.mean(s.fp, axis=0)
        np.testing.assert_allclose((centers.min(axis=0) + centers.max(axis=0)) / 2, [50, 40])

    def test_auto_tilt_scan_returns_home(self):
        tilts = []

        def cap(ucs, pose, cancel):
            tilts.append(U.axis_angle_deg(pose, (0, 0, 0, *self.m.fixed_rpy)))
            x, y, _ = U.to_ucs(ucs, pose[:3])
            return FakeShot(x, y)
        home = self.auto_scan(cap)
        self.assertIsNone(self.m.guide, self.m.surface_notice)
        self.assertGreater(len(tilts), 2)
        self.assertTrue(all(abs(t - SM.AUTO_TILT_DEG) < .05 for t in tilts))      # все кадры -- с наклоном 12°
        np.testing.assert_allclose(self.arm.p, home, atol=1e-6)                   # и обратно ровно в исходную
        self.assertEqual(self.m.survey.error, "")
        self.assertIsNotNone(self.m.survey.candidate)
        self.m._working_pose()

    def test_auto_tilt_refusal_says_why(self):
        self.arm.inverse_kin = lambda *a, **k: None
        with self.assertRaises(RuntimeError) as e:
            self.auto_scan(lambda ucs, pose, cancel: FakeShot(*U.to_ucs(ucs, pose[:3])[:2]))
        self.assertIn("нет решения кинематики -- 12", str(e.exception))

    def test_auto_tilt_bad_frame0_goes_home_without_frames(self):
        def cap(ucs, pose, cancel):
            dark = FakeShot(50, 40)
            dark.depth[:] = 0
            dark.depth[:5, :5] = 250
            return dark
        home = self.auto_scan(cap)
        self.assertIsNone(self.m.guide)
        self.assertIn("мало глубины", self.m.surface_notice)
        np.testing.assert_allclose(self.arm.p, home, atol=1e-6)
        self.assertEqual(self.m.survey.views, 0)

    def test_far_camera_is_refused_on_frame0(self):
        self.go_start()
        far = FakeShot(50, 40)
        far.depth[:] = 320.0                     # 2026-12-15: 285-325 мм -- ложный подъём на краю кадра
        self.cmd("mode", mode="scan")
        with patch.object(surface_camera, "capture", return_value=far):
            self.cmd("scan")
            self.assertTrue(self.t.ticks(lambda: self.m.scanning is None, 3))
        self.assertEqual(self.m.survey.views, 0)
        self.assertIn("далеко", self.m.surface_notice)

    def test_needs_tip_calibration(self):
        with patch.object(SM, "tip_flange", return_value=None):
            with self.assertRaisesRegex(RuntimeError, "milling_camera_tip"):
                self.cmd("mode", mode="scan")



class J6AdviceTest(unittest.TestCase):
    def test_small_j6_margin_is_advice_not_a_block(self):
        from rawshan.processes.milling import wrist
        limits = ([-360.0] * 6, [360.0] * 6)
        joints = [0, 0, 90, 0, 90, -358.76]
        p = wrist.require_start(joints, limits, guided=True)      # не бросает
        self.assertFalse(p["blocked"])
        self.assertTrue(p["warning"])
        with patch.object(wrist, "J6_START_BLOCK", True):
            with self.assertRaisesRegex(RuntimeError, "запас 1.24"):
                wrist.require_start(joints, limits)


if __name__ == "__main__":
    unittest.main()


class CameraSessionTest(unittest.TestCase):
    """Скан: камера открывается один раз (прогрев 3 с), дальше кадры -- только сброс снятого на ходу."""

    def test_one_open_per_scan(self):
        opened, closed, warm = [], [], []

        class Ctx:
            def __exit__(self, *a):
                closed.append(1)
        cam = SimpleNamespace(intrinsics=SimpleNamespace(width=4, height=2, fx=1., fy=1., cx=2., cy=1.))

        def fake_open():
            opened.append(1)
            return Ctx(), cam

        def fake_average(c, cancel, frames=24, warmup=3.0, stats=None):
            warm.append(warmup)
            d = np.full((2, 4), 250.0, np.float32)
            return d, d
        cancel = SimpleNamespace(is_set=lambda: False)
        with patch.object(surface_camera, "_open_camera", side_effect=fake_open), \
                patch.object(surface_camera, "average", side_effect=fake_average), \
                patch.object(surface_camera, "_preview", return_value=b""), \
                patch.dict("sys.modules", {"pyorbbecsdk": SimpleNamespace(),
                                           "rawshan.hw.camera.ferret_camera": SimpleNamespace()}):
            surface_camera.session_begin()
            for _ in range(3):
                surface_camera.capture(None, None, cancel, raw=True)
            self.assertEqual((len(opened), len(closed)), (1, 0))
            self.assertEqual(warm, [3.0, surface_camera.REWARM_S, surface_camera.REWARM_S])
            surface_camera.session_end()
            self.assertEqual(len(closed), 1)
            surface_camera.capture(None, None, cancel, raw=True)       # вне скана -- открыл и закрыл
            self.assertEqual((len(opened), len(closed)), (2, 2))

    def test_windows_opens_per_frame(self):
        opened, closed = [], []

        class Ctx:
            def __exit__(self, *a):
                closed.append(1)
        cam = SimpleNamespace(intrinsics=SimpleNamespace(width=4, height=2, fx=1., fy=1., cx=2., cy=1.))
        d = np.full((2, 4), 250.0, np.float32)
        cancel = SimpleNamespace(is_set=lambda: False)
        with patch.object(surface_camera, "KEEP_OPEN", False), \
                patch.object(surface_camera, "_open_camera", side_effect=lambda: (opened.append(1), (Ctx(), cam))[1]), \
                patch.object(surface_camera, "average", return_value=(d, d)), \
                patch.object(surface_camera, "_preview", return_value=b""), \
                patch.dict("sys.modules", {"pyorbbecsdk": SimpleNamespace(),
                                           "rawshan.hw.camera.ferret_camera": SimpleNamespace()}):
            surface_camera.session_begin()
            for _ in range(3):
                surface_camera.capture(None, None, cancel, raw=True)
            surface_camera.session_end()
        self.assertEqual((len(opened), len(closed)), (3, 3))     # как до 2026-12-15: кадр -- открыть и закрыть
