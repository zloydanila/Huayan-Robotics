"""Automatic UCS and grid sequence. Fake controller, no hardware or calibration writes."""
import json
import unittest
from unittest.mock import patch

import numpy as np

import test_milling_machine as fixture
from rawshan.processes.milling import guided, programs, ucs


class SetupTest(unittest.TestCase):
    def setUp(self):
        t = fixture.MachineTest()
        t.setUp()
        self.addCleanup(t.tearDown)
        self.m, self.arm = t.m, t.arm
        self.m.open_program("sq.nc")
        self.m._store["tool_axis_src"] = "touches"
        self.arm.p[:] = (500, 0, 100, 0, 90, 0)
        self.m.tick()
        self.arm.move_to_pose = self.move
        settled = patch.object(guided, "SETTLE", 0)
        settled.start()
        self.addCleanup(settled.stop)

    def move(self, pose, speed_mm_s, acc_mm_s2, radius_mm):
        self.assertEqual(radius_mm, 0)
        self.assertLessEqual(speed_mm_s, 40)
        self.arm.moves.append(tuple(pose))
        self.arm.p[:] = pose

    def cmd(self, name, **args):
        self.m.command("surface_"+name, rev=self.m.surface_rev, **args)
        json.dumps(self.m.snapshot(), allow_nan=False)

    def pump(self):
        for _ in range(500):
            g = self.m.guide
            if not g or g.phase == "wait":
                return
            g.heartbeat(7)
            self.m.tick()
        self.fail(self.m.snapshot()["surface"])

    def plan(self, kind="wall", size=3, clearance=20):
        self.cmd("setup", kind=kind, size=size, clearance=clearance)
        self.assertFalse(self.arm.moves)

    def start(self):
        g = self.m.guide
        self.cmd("setup_start", owner=7, kind=g.axes["kind"], size=g.size, clearance=g.clearance, turn=g.axes["turn"])
        self.m.tick()  # no movement before first heartbeat
        self.assertFalse(self.arm.moves)
        self.pump()

    def touch(self, steps=6):
        for _ in range(steps):
            self.cmd("step", owner=7, step=-2)
            self.pump()
        before = len(self.arm.moves)
        frame = self.m.guide.frame.copy()
        tip = ucs.to_ucs(frame, self.arm.p[:3])
        self.cmd("next", owner=7)
        self.pump()
        # First movement after every confirmation must be a separate normal retract.
        np.testing.assert_allclose(ucs.to_ucs(frame, self.arm.moves[before][:3]), [*tip[:2], 20], atol=.001)

    @patch("rawshan.processes.milling.wrist.J6_START_BLOCK", True)   # запрет выключен по умолчанию (2026-12-15)
    def test_j6_before_setup_and_before_accepting_plan(self):
        self.m.points[0] = [1, 2, 3]
        q = self.arm.read_joint_pose()
        self.arm.read_joint_pose = lambda: (*q[:5], -357.)
        with self.assertRaisesRegex(RuntimeError, "запас 3.00°"):
            self.plan()
        self.arm.read_joint_pose = lambda: q
        self.plan()
        self.arm.read_joint_pose = lambda: (*q[:5], 353.)
        with self.assertRaisesRegex(RuntimeError, "от 10°"):
            self.start()
        self.assertEqual(self.m.points[0], [1, 2, 3])
        self.assertFalse(self.arm.moves or self.arm.queued or self.arm.servo_log)

    def test_wall_grid_reuses_corners_and_waits_for_apply(self):
        self.plan()
        self.assertEqual(len(self.m.guide.stops), 8)
        self.start()
        np.testing.assert_allclose(np.array(self.arm.moves)[:, :3],
                                   [[480, 0, 100], [480, -53, 100], [488, -53, 100]], atol=.001)
        with self.assertRaises(RuntimeError):
            self.cmd("next", owner=7)
        for i in range(8):
            self.assertIsNotNone(self.m.guide, self.m.surface_notice)
            if i < 3:
                self.assertIsNone(self.m.ucs)
            if i == 3:
                self.assertEqual(self.m.survey.missing, 5)
                self.assertEqual(self.m.survey.target(), [26.5, 33.])
            self.touch(5 if i == 1 else 6)
        self.assertIsNone(self.m.guide)
        self.assertEqual(self.m.zero, [0., 0., 0.])
        self.assertAlmostEqual(self.m.twist.z4, 2.)
        self.assertAlmostEqual(self.m.survey.raw[-1, -1], 2.)
        self.assertIsNone(self.m.survey.grid)
        with self.assertRaises(RuntimeError):
            self.m.start_check()
        self.cmd("apply")
        self.assertIsNotNone(self.m.survey.grid)
        self.assertIsNone(self.m.job)

    def test_floor_no_grid_or_dense(self):
        for size in (0, 5):
            self.arm.moves.clear()
            self.arm.p[:] = (300, 10, 100, 180, 0, 0)
            self.plan("table", size)
            self.start()
            np.testing.assert_allclose(self.arm.moves[0][:3], [300, 10, 120])
            for _ in range(size**2 - 1 if size else 3):
                self.touch()
            self.assertIsNone(self.m.guide)
            self.assertIsNotNone(self.m.ucs)
            self.assertEqual(self.m.touch_seq % 4, 0)
            self.assertAlmostEqual(self.arm.p[2], 120)
            self.assertFalse(self.m._store["ucs"])                     # сохранение -- только кнопкой
            if size:
                self.assertEqual(len(self.m.survey.controls), 21)
                self.assertIsNotNone(self.m.survey.candidate)
            else:
                self.assertIsNone(self.m.survey)
                self.assertEqual(self.m.surface_method, "fast")

    def test_table_turn_controls_route_and_preserves_outward_retract(self):
        for turn, vx, vy in ((180, -1, 0), (90, 0, 1), (270, 0, -1), (0, 1, 0)):
            with self.subTest(turn=turn):
                self.arm.moves.clear()
                self.arm.p[:] = (300, 10, 100, 180, 0, 0)
                self.cmd("setup", kind="table", size=3, clearance=20, turn=turn)
                a = self.m.guide.snapshot()["setup"]
                self.assertEqual(a["turn"], turn)
                x, y, z = [vx, vy, 0], [-vy, vx, 0], [0, 0, 1]
                np.testing.assert_allclose(a["axes"], np.column_stack([x, y, z]), atol=1e-6)
                with self.assertRaisesRegex(RuntimeError, "Пересчитайте"):
                    self.cmd("setup_start", owner=7, kind="table", size=3, clearance=20, turn=(turn+90)%360)
                self.assertFalse(self.arm.moves or self.m.guiding)
                self.start()
                np.testing.assert_allclose(np.array(self.arm.moves)[:, :3],
                                           [[300, 10, 120], [300+53*vx, 10+53*vy, 120],
                                            [300+53*vx, 10+53*vy, 112]], atol=.001)
                for _ in range(8):
                    self.touch()
                np.testing.assert_allclose(ucs.rot(*self.m.ucs[3:]), a["axes"], atol=1e-6)
                self.assertIsNotNone(self.m.survey.candidate)
                self.assertIsNone(self.m.job)

    def test_inconsistent_touch_waits_for_operator_and_can_be_rechecked(self):
        self.plan()
        self.start()
        for _ in range(5):  # +2 mm over a 53 mm baseline is already >2 degrees
            self.cmd("step", owner=7, step=-2)
            self.pump()
        before = len(self.arm.moves)
        self.assertIn("ΔZ +2.00", self.m.guide.snapshot()["setup"]["contact_issue"])
        with self.assertRaisesRegex(RuntimeError, "наклон"):
            self.cmd("next", owner=7)
        self.assertEqual(self.m.guide.phase, "wait")
        self.assertIsNone(self.m.points[1])
        self.assertEqual(len(self.arm.moves), before)
        self.cmd("step", owner=7, step=.1)
        self.pump()
        self.cmd("step", owner=7, step=-.1)
        self.pump()
        self.touch(1)
        self.touch()
        for _ in range(4):
            self.cmd("step", owner=7, step=-2)
            self.pump()
        with self.assertRaisesRegex(RuntimeError, "1–2–3"):
            self.cmd("next", owner=7)
        self.assertIsNone(self.m.points[2])
        self.assertIsNone(self.m.ucs)
        self.touch(2)
        self.assertIsNotNone(self.m.ucs)

    def test_uneven_sheet_after_camera_leveling(self):
        """Верх листа на 4 мм выше низа: фреза выставлена по снимку, значит это неровность, а не её наклон."""
        for size in (0, 3):
            with self.subTest(size=size):
                self.arm.moves.clear()
                self.arm.p[:] = (500, 0, 100, 0, 90, 0)
                self.m.tick()
                self.m.surface_normal = dict(normal=[-1., 0., 0.], corrected=True)
                self.plan(size=size)
                self.start()
                for steps in (6, 4, 4):                   # точка 2 на 0, точки 4 и 3 на +4 мм
                    self.assertEqual(self.m.guide.snapshot()["setup"]["contact_issue"], "")
                    self.touch(steps)
                self.assertEqual(self.m.ucs_source, "camera", self.m.surface_notice)
                np.testing.assert_allclose(ucs.rot(*self.m.ucs[3:6])[:, 2], [-1, 0, 0], atol=1e-4)
                heights = [ucs.to_ucs(self.m.ucs, p)[2] for p in self.m.points]
                np.testing.assert_allclose(heights, [0, 0, 4, 4], atol=.01)
                with self.assertRaises(RuntimeError):     # без карты Z запуска нет
                    self.m._zcorr()
                if size:
                    self.assertTrue(self.m.guiding)
                    self.assertEqual((self.m.surface_method, self.m.survey.missing), ("precise", 5))
                    self.m.stop("тест")
                    continue
                self.assertEqual(self.m.surface_method, "scan")
                self.m.command("ucs_save", ucs="uneven")
                self.m._invalidate_ucs()
                self.m.command("ucs_load", ucs="uneven")
                self.assertEqual((self.m.ucs_source, self.m.points[3] is not None), ("camera", True))

    def test_cut_on_the_edge_tolerates_touch_error_only(self):
        """2026-12-24: рез от X 0, край 1-3 по касаниям ушёл на сотые -- обход терял все четыре касания."""
        from types import SimpleNamespace as NS
        from rawshan.processes.milling import check, twist
        prog = NS(moves=[NS(kind="cut", line=4, pts=[(0., .14, -3.), (300., 49.86, -3.)])])
        t = twist.Twist((303., 0., 0.), (.2, 53., 0.), (303.1, 52.9, .3))
        check.require_cut_area(prog, (0., 0., 0.), t)
        for zero in ((-.6, 0., 0.), (0., -.7, 0.), (4., 0., 0.)):
            with self.assertRaises(check.OutsideCutArea):
                check.require_cut_area(prog, zero, t)

    def test_leveling_of_another_orientation_does_not_hide_tilt(self):
        n = np.array([-1., 0., .06])                      # снимок был при другом угле фрезы (3,4°)
        self.m.surface_normal = dict(normal=(n / np.linalg.norm(n)).tolist(), corrected=True)
        self.plan()
        self.start()
        for _ in range(5):
            self.cmd("step", owner=7, step=-2)
            self.pump()
        with self.assertRaisesRegex(RuntimeError, "Параллельно поверхности"):
            self.cmd("next", owner=7)

    def test_level_table_no_artificial_slope_and_same_cutter_checks(self):
        self.arm.p[:] = (300, 10, 100, 180, 1.2, 0)
        self.cmd("setup", kind="table", size=0, clearance=20, turn=180)
        self.assertGreater(abs(self.m.guide.axes["rot"][2, 0]*295), 6.)
        self.cmd("setup", kind="level", size=0, clearance=20, turn=180)
        with self.assertRaisesRegex(RuntimeError, "Пересчитайте"):
            self.cmd("setup_start", owner=7, kind="table", size=0, clearance=20, turn=180)
        self.assertFalse(self.arm.moves)
        self.cmd("setup_start", owner=7, kind="level", size=0, clearance=20, turn=180)
        self.pump()
        np.testing.assert_allclose(np.asarray(self.arm.moves)[:, :3],
                                   [[300, 10, 120], [247, 10, 120], [247, 10, 112]], atol=.001)
        for _ in range(3):
            self.touch()
        self.assertAlmostEqual(self.m.tool_to_part_deg, 1.2, places=4)
        np.testing.assert_allclose(self.m.ucs[:3], [300, 10, 100])
        self.assertEqual(self.m.zero, [0., 0., 0.])
        self.arm.p[4] = 2.01
        with self.assertRaisesRegex(RuntimeError, "2.01"):
            self.cmd("setup", kind="level", size=0, clearance=20, turn=180)

    def test_shorter_grid_only_after_four_corners_and_explicit_start(self):
        args = dict(kind="table", size=5, clearance=20, turn=180)
        self.arm.p[:] = (300, 10, 100, 180, 0, 0)
        for wait in (0, 8, 9.0, True):
            with self.assertRaisesRegex(RuntimeError, "высоту ожидания"):
                self.cmd("setup", grid_wait=wait, **args)
        self.cmd("setup", grid_wait=9, **args)
        with self.assertRaisesRegex(RuntimeError, "Пересчитайте"):
            self.cmd("setup_start", owner=7, **args)
        self.assertFalse(self.arm.moves)
        self.cmd("setup_start", grid_wait=9, owner=7, **args)
        self.pump()
        for _ in range(3):
            self.assertAlmostEqual(self.arm.p[2], 112.)
            self.touch()
        for _ in range(21):
            self.assertAlmostEqual(self.arm.p[2], 109.)
            for _ in range(2):
                self.cmd("step", owner=7, step=-.5)
                self.pump()
            self.touch(4)
        self.assertIsNone(self.m.guide)
        self.assertIsNotNone(self.m.survey.candidate)
        self.assertIsNone(self.m.survey.grid)
        self.assertAlmostEqual(self.arm.p[2], 120.)

    def test_transient_wait_outlier_never_confirms_or_recenters(self):
        self.plan()
        self.start()
        g = self.m.guide
        self.arm.p[0] += .3                       # качание 0,3 мм в ожидании касания -- не СТОП (2026-12-18)
        self.m.tick()
        self.assertEqual(g.phase, "wait")
        self.arm.p[0] -= .3
        old, p, n = self.m.surface_rev, g.expected, len(self.arm.moves)
        self.arm.p[0] += .505
        self.m.tick()
        self.assertEqual(g.phase, "verify")
        with self.assertRaises(RuntimeError):
            self.m.command("surface_next", owner=7, rev=old)
        with self.assertRaises(RuntimeError):
            self.cmd("hold", owner=7, dir="z-", speed=2)
        self.arm.p[0] -= .505
        self.m.tick()
        self.assertEqual(g.phase, "verify")
        self.m.tick()
        self.assertEqual(g.phase, "wait")
        self.assertEqual(p, g.expected)
        self.assertEqual(n, len(self.arm.moves))
        self.assertIsNone(self.m.points[1])
        self.arm.p[0] += .505
        for _ in range(5):
            self.m.tick()
        self.assertIsNone(self.m.guide)
        self.assertIn("0.505", self.m.surface_notice)
        self.assertEqual(n, len(self.arm.moves))

    def test_borderline_transfer_waits_before_next_leg(self):
        self.plan()
        self.cmd("setup_start", kind="wall", size=3, clearance=20, owner=7)
        g = self.m.guide
        for _ in range(100):
            g.heartbeat(7)
            self.m.tick()
            if len(self.arm.moves) == 2:
                break
        self.assertEqual(g.phase, "moving")
        self.arm.p[0] += .206
        self.m.tick()
        self.assertEqual(g.phase, "verify")
        self.arm.p[0] -= .206
        self.m.tick()
        self.m.tick()
        self.assertEqual(len(self.arm.moves), 2)
        self.pump()
        self.assertEqual(len(self.arm.moves), 3)
        self.arm.p[0] += .551                     # в ожидании касания допуск 0,5 мм
        self.m.tick()
        self.assertIsNone(self.m.guide)
        self.assertIn("0.551", self.m.surface_notice)

    def test_recheck_aborts_immediately_on_movement(self):
        self.plan()
        self.start()
        self.arm.p[0] += .205
        self.m.tick()
        self.arm.is_motion_done = lambda: False
        self.m.tick()
        self.assertIsNone(self.m.guide)
        self.assertEqual(len(self.arm.moves), 3)

    def test_z_roundoff_is_not_a_larger_travel_allowance(self):
        self.plan()
        self.start()
        for _ in range(9):
            self.cmd("step", owner=7, step=-2)
            self.pump()
        self.cmd("step", owner=7, step=.1)
        self.pump()
        self.arm.p[0] += 1e-12
        self.cmd("step", owner=7, step=-.1)
        self.pump()
        self.arm.p[0] += .01
        self.m.tick()
        self.assertAlmostEqual(self.m.guide.current[2], -6.01)
        with self.assertRaisesRegex(RuntimeError, "вне диапазона"):
            self.cmd("step", owner=7, step=-.1)
        with self.assertRaisesRegex(RuntimeError, "больше 6"):
            self.cmd("next", owner=7)
        self.assertIsNone(self.m.points[1])
        self.cmd("step", owner=7, step=.1)
        self.pump()
        self.assertAlmostEqual(self.m.guide.current[2], -5.91)

    def test_invalid_turn_and_axis_diagnostic(self):
        for turn in (True, 1, -90, 180., "0", None):
            with self.assertRaisesRegex(RuntimeError, "направление"):
                self.cmd("setup", kind="wall", size=0, clearance=20, turn=turn)
        self.arm.p[4] = 82
        with self.assertRaisesRegex(RuntimeError, "8.00°"):
            self.plan()
        self.assertFalse(self.arm.moves)

    def test_wrong_kind_axis_clearance_direction(self):
        for args in (("table",), ("wall", 4), ("wall", 3, 10), ("other",)):
            with self.assertRaises(RuntimeError):
                self.plan(*args)
        self.arm.p[4] = -90
        with self.assertRaises(RuntimeError):
            self.plan()
        self.arm.p[4] = 90
        self.m._store.pop("tool_axis_src")
        with self.assertRaises(RuntimeError):
            self.plan()
        self.assertFalse(self.arm.moves)

    def test_stale_preview_and_disconnect(self):
        self.plan()
        self.arm.p[0] += .4
        with self.assertRaises(RuntimeError):
            self.start()
        self.assertIsNone(self.m.points[0])
        self.plan()
        self.start()
        with self.assertRaises(RuntimeError):
            self.cmd("step", owner=9, step=-2)
        with self.assertRaises(RuntimeError):
            self.m.command("ucs_tool")
        self.m.guide.last_seen -= 5
        self.m.tick()
        self.assertIsNone(self.m.guide)
        self.assertIsNone(self.m.ucs)
        self.assertEqual(len(self.arm.moves), 3)

    def test_wrong_button_or_modified_choice_cannot_start(self):
        self.plan()
        with self.assertRaises(RuntimeError):
            self.cmd("start", owner=7)
        with self.assertRaises(RuntimeError):
            self.cmd("setup_start", kind="wall", size=5, clearance=20, owner=7)
        self.assertIsNone(self.m.points[0])
        self.assertFalse(self.m.guiding)

    def test_noncoincident_corner_blocks_unplanned_grid_motion(self):
        self.plan()
        self.start()
        self.touch()
        self.touch()
        # A small positioning error passes the approach tolerance but must not silently
        # reuse a measurement >0.05 mm away, or add an unconfirmed stop to the grid.
        self.arm.p[2] += .12
        self.touch()
        self.assertIsNone(self.m.guide)
        self.assertIsNone(self.m.survey)
        with self.assertRaises(RuntimeError):
            self.m.start_check()
        self.assertAlmostEqual(self.arm.p[0], 480)

    def test_changed_orientation_and_unreachable_route(self):
        self.plan()
        self.arm.p[4] += .5
        with self.assertRaises(RuntimeError):
            self.start()
        self.arm.p[4] -= .5
        self.arm.inverse_kin = lambda *a, **k: None
        self.start()
        self.assertIsNone(self.m.guide)
        self.assertFalse(self.arm.moves)

    def test_file_change_cancels(self):
        self.plan()
        self.start()
        programs.save("sq.nc", fixture.ARCS)
        self.m.tick()
        self.assertIsNone(self.m.guide)
        self.assertIsNone(self.m.ucs)
        self.assertEqual(len(self.arm.moves), 3)

    def test_stop_after_first_contact_and_stale_confirm(self):
        self.plan()
        self.start()
        self.touch()
        self.m.stop()
        with self.assertRaises(RuntimeError):
            self.cmd("next", owner=7)
        self.assertIsNone(self.m.ucs)
        self.assertIsNone(self.m.survey)
        self.assertIsNone(self.m.guide)
