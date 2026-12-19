"""Регрессии проверки S18.4. Только локальные имитаторы Ferret и руки."""
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from apps.mill.service import MillService
import test_milling_scan_extension as ext
import test_milling_scan_placement as fit
import test_milling_scan_reuse as reuse


class ScanReview(unittest.TestCase):
    def fixture(self, cls):
        case = cls()
        self.addCleanup(case.doCleanups)
        case.setUp()
        return case

    def test_two_series_started_in_one_second_do_not_overwrite_depth(self):
        a = self.fixture(reuse.ReuseTest)
        m, t = a.m, a.t
        pose = list(m._scan_pose())
        with patch.object(fit.SM.time, "strftime", return_value="20261219_123456"):
            a.old.add_shot(a.good(m.ucs, pose, None), pose)
            path = Path(a.old.folder, "shot_00", "depth.npz")
            original = path.read_bytes()
            t.cmd("mode", mode="scan")
            shot = a.good(m.ucs, pose, None)
            shot.depth[:] += 1
            m.survey.add_shot(shot, pose)
        self.assertNotEqual(a.old.folder, m.survey.folder)
        self.assertEqual(original, path.read_bytes())
        self.assertNotEqual(original, Path(m.survey.folder, "shot_00", "depth.npz").read_bytes())

    def test_expanded_corners_above_wait_height(self):
        path = "G21 G90\nG0 Z5\nG0 X0 Y0\nG1 Z-1 F600\nG1 X100\nY30\nX0\nY0\nG0 Z5\nM30\n"
        for peak in (13., 6.2, 5.5):
            with self.subTest(peak=peak):
                s = fit.synthetic(path, fit.stock(20, 30))
                s.outside_ucs = True
                x, y = np.meshgrid(s._wide_x, s._wide_y)
                z = peak * np.maximum(x - 20., 0.) / 83.
                z[(x < 0.) | (x > 115.)] = np.nan
                p = fit.fit.PAD
                s._wide = [z, z.copy()]
                s.H = [h[p:-p, p:-p] for h in s._wide]
                s.solve()
                plan = s.quality["placement"]["extension"]
                self.assertEqual(plan["status"], "blocked" if peak > 6 else "touch", plan)
                if peak > 6:
                    with self.assertRaises(RuntimeError):
                        s.extension("touch")

    def test_raw_z_outside_contact_range_before_plane_fit(self):
        for z in (13., -7.):
            with self.subTest(z=z):
                s = fit.synthetic()
                s.H = [np.full((len(s.ye), len(s.xe)), z) for _ in range(2)]
                s.solve()
                self.assertFalse(s.quality["can_control"], s.result)
                self.assertIsNone(s.candidate)
                self.assertIn("6 мм", s.error)

    def test_confirm_small_offset_then_stationary_during_reuse(self):
        a = self.fixture(ext.ExtensionTest)
        t = a.t
        command = t.cmd

        def shifted(name, **args):
            if name == "expand":
                t.arm.p[1] += .15
            return command(name, **args)

        with patch.object(t, "cmd", side_effect=shifted):
            a.test_program_already_outside_ucs_survey_then_expand_both_sides()

    def test_setup_changed_before_first_tilt(self):
        for changed in ("tip", "camera"):
            with self.subTest(changed=changed):
                a = self.fixture(reuse.ReuseTest)
                m, t = a.m, a.t
                t.cmd("plan", clearance=20)
                self.assertTrue(m.guide.auto)
                moves = list(t.arm.moves)
                if changed == "camera":
                    a.calib.return_value = None
                tip = m.survey.tip + (1. if changed == "tip" else 0.)
                with (patch.object(fit.SM, "tip_flange", return_value=tip),
                      patch.object(reuse.surface_camera, "session_begin") as camera):
                    with self.assertRaisesRegex(RuntimeError, "Вылет инструмента|Привязка камеры"):
                        t.cmd("start", owner=t.owner)
                    camera.assert_not_called()
                self.assertFalse(m.guiding)
                self.assertEqual(t.arm.moves, moves)
                a.capture.assert_not_called()

    def test_first_manual_shot_requires_same_setup(self):
        a = self.fixture(reuse.ReuseTest)
        a.calib.return_value = None
        with self.assertRaisesRegex(RuntimeError, "Привязка камеры"):
            a.m._scan_capture(a.old)
        a.capture.assert_not_called()

    def scanned(self):
        a = self.fixture(reuse.ReuseTest)
        s = a.old
        pose = list(a.m._scan_pose())
        for _ in range(2):
            s.add_shot(a.good(s.ucs, pose, None), pose)
        s.return_pose = pose
        s.solve()
        self.assertIsNotNone(s.candidate, s.error)
        return a

    def test_original_scan_checks_calibration_when_applying(self):
        a = self.scanned()
        a.calib.return_value = None
        with self.assertRaisesRegex(RuntimeError, "Привязка"):
            a.t.cmd("apply")
        self.assertIsNone(a.old.grid)

    def test_no_control_after_tool_changes_since_preview(self):
        a = self.scanned()
        a.t.cmd("control", clearance=20)
        moves = list(a.t.arm.moves)
        with patch.object(fit.SM, "tip_flange", return_value=np.array([0., 0., 4.])):
            with self.assertRaisesRegex(RuntimeError, "Вылет"):
                a.t.cmd("start", owner=a.t.owner)
        self.assertFalse(a.m.guiding)
        self.assertEqual(moves, a.t.arm.moves)

    def test_recalibration_after_apply_blocks_trajectory(self):
        a = self.fixture(reuse.ReuseTest)
        a.prepare(dark=0)
        a.transfer()
        a.t.cmd("apply")
        a.calib.return_value = None
        with self.assertRaisesRegex(RuntimeError, "Привязка"):
            a.m.start_check()
        self.assertIsNone(a.m._check_job)

    def test_large_offset_before_confirm_keeps_old_ucs(self):
        a = self.fixture(ext.ExtensionTest)
        fit.place(a.s, lambda x, y: y <= 0, wide=True)
        a.touches()
        a.t.arm.p[1] += .21
        with self.assertRaisesRegex(RuntimeError, "Поза"):
            a.t.cmd("expand", x=0., y=10.)
        self.assertEqual(a.coordinates(), a.before)
        self.assertIs(a.m.survey, a.s)
        self.assertIsNone(a.m.scanning)

    def test_rejected_second_start_does_not_invalidate_good_capture(self):
        a = self.fixture(reuse.ReuseTest)
        a.prepare()
        s = a.transfer()
        m, t = a.m, a.t
        rev = m.surface_rev
        t.cmd("start", owner=t.owner)
        for _ in range(1000):
            if m.scanning:
                break
            m.guide.heartbeat(t.owner)
            m.tick()
        self.assertIsNotNone(m.scanning)
        # Управляем очередью сервиса синхронно, без сокетов и фонового опроса.
        with tempfile.TemporaryDirectory() as d, patch("threading.Thread.start"):
            service = MillService(store_file=d + "/mill.json")
            service.machine, service.status = m, "ready"
            self.assertTrue(service.command("surface_start", rev=rev, owner=t.owner))
            service._handle_commands()
            self.assertIn("не выполнена", service.messages[-1]["text"])
        t.pump_guide()
        self.assertEqual(a.capture.call_count, 2, m.surface_notice)
        self.assertIsNotNone(s.candidate, m.surface_notice)
        self.assertFalse(m.surface_notice)
        np.testing.assert_allclose(t.arm.p, a.home, atol=1e-6)
