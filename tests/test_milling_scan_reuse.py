"""Перенос Ferret и короткий маршрут только по слабым местам. Виртуальная стена."""
from pathlib import Path
from types import SimpleNamespace
import json
import unittest
from unittest.mock import patch

import numpy as np

import test_milling_scan as fixture
from test_milling_scan_extension import camera_calibration, flat_shot
from rawshan.processes.milling import scan_extension, scan_map as SM, surface_camera, ucs as U


class ReuseTest(unittest.TestCase):
    def setUp(self):
        self.t = t = fixture.ScanTest()
        self.addCleanup(t.doCleanups)
        t.setUp()
        self.calib = self.enterContext(patch("rawshan.calib.to_base.calibration",
                                             return_value=camera_calibration()))
        self.capture = self.enterContext(patch.object(surface_camera, "capture", side_effect=self.good))
        self.m = t.m
        t.go_start()
        t.cmd("mode", mode="scan")
        self.old = t.m.survey
        self.old.reuse_clearance = 36.

    @staticmethod
    def good(ucs, pose, cancel):
        shot = flat_shot(ucs, pose, width=160, height=190)
        # Пересечение луча с Z=0, в том числе при наклоне камеры.
        v, u = np.indices(shot.depth.shape)
        direction = shot._project(u, v, np.ones_like(shot.depth)) - shot.t
        shot.depth[:] = -shot.t[2] / direction[..., 2]
        return shot

    @classmethod
    def dark(cls, ucs, pose, cancel):
        shot = cls.good(ucs, pose, cancel)
        v, u = np.indices(shot.depth.shape)
        pts = shot._project(u, v, shot.depth)
        shot.depth[(abs(pts[..., 0]-50) < 3) & (abs(pts[..., 1]-80) < 3)] = 0
        return shot

    def prepare(self, dark=3, tilt=0):
        m, t, s = self.m, self.t, self.old
        orientation = list(s.cut_rpy)
        orientation[1] -= tilt
        for i, x in enumerate([46., 54., 50.]):
            pose = (*U.from_ucs(s.ucs, [x, 40., 150.]), *orientation)
            s.add_shot((self.dark if i < dark else self.good)(s.ucs, pose, None), pose)
        s.return_pose = list(m._scan_pose())
        t.cmd("mode", mode="scan")
        self.home = (*U.from_ucs(m.ucs, [0., 80., 36.]), *m.fixed_rpy)
        t.arm.p[:] = self.home
        m.tick()
        self.moves = list(t.arm.moves)

    def transfer(self):
        self.m._reuse_scan(self.old, self.m._working_pose())
        self.assertTrue(self.t.t.ticks(lambda: self.m.scanning is None, 10))
        self.capture.assert_not_called()
        self.assertEqual(self.moves, self.t.arm.moves)
        self.assertIsNone(self.m.survey.grid)
        return self.m.survey

    def run_extra(self):
        self.t.cmd("start", owner=self.t.owner)
        self.t.pump_guide()
        np.testing.assert_allclose(self.t.arm.p, self.home, atol=1e-6)

    def test_two_views_for_a_hole_and_separate_recording(self):
        self.prepare()
        folder = Path(self.old.folder)
        before = {p: p.read_bytes() for p in folder.rglob("*") if p.is_file()}
        s = self.transfer()
        self.assertTrue(s.quality["can_rescan"], s.error or self.m.surface_notice)
        self.assertEqual(len(s.quality["extra"]), 2)
        self.assertFalse(self.m.guide.active)
        self.assertEqual(self.m.guide.clearance, 36.)
        self.assertIsNone(s.candidate)
        self.run_extra()
        self.assertEqual(self.capture.call_count, 2)
        first = U.to_ucs(s.ucs, self.t.arm.moves[len(self.moves)][:3])
        np.testing.assert_allclose(first, [0, 80, 150], atol=1e-6)
        self.assertEqual(s.reuse["added"], 2)
        self.assertEqual(s.views, 5)
        self.assertIsNotNone(s.candidate, s.error or self.m.surface_notice)
        self.assertIsNone(s.grid)
        self.assertIsNone(self.m.guide)
        self.assertNotEqual(s.folder, self.old.folder)
        saved = json.loads((Path(s.folder) / "reuse.json").read_text())
        self.assertEqual(saved["frames"], [0, 1, 2])
        self.assertEqual(saved["source"], folder.name)
        self.assertEqual(before, {p: p.read_bytes() for p in folder.rglob("*") if p.is_file()})
        self.assertEqual(len(list(Path(s.folder).glob("shot_*"))), 2)
        self.t.cmd("apply")
        self.assertIs(s.grid, s.candidate)

    def test_tilt_only_after_lift_and_restore_before_descent(self):
        self.prepare(tilt=8)
        s = self.transfer()
        self.assertIsNotNone(self.m.guide, s.error or self.m.surface_notice)
        kinds = [stop[0] for stop in self.m.guide.stops]
        self.assertEqual(kinds[:3], ["lift", "across", "tilt"])
        self.assertEqual(kinds[-3:], ["dock", "across", "lower"])
        self.run_extra()
        self.assertIsNotNone(s.candidate, s.error or self.m.surface_notice)
        poses = self.t.arm.moves[len(self.moves):]
        for pose in poses:
            if U.axis_angle_deg(pose, self.home) > .05:
                self.assertGreater(U.to_ucs(s.ucs, pose[:3])[2], 149.)
        np.testing.assert_allclose(poses[-3], self.old.return_pose, atol=1e-6)
        np.testing.assert_allclose(poses[-2][3:], self.home[3:], atol=1e-6)
        np.testing.assert_allclose(poses[-2][:2], U.from_ucs(s.ucs, [0., 80., 150.])[:2], atol=1e-6)

    def test_camera_failure_invalidates_new_plan(self):
        self.prepare()
        s = self.transfer()
        self.capture.side_effect = RuntimeError("Обрыв камеры")
        self.t.cmd("start", owner=self.t.owner)
        self.t.pump_guide()
        self.assertEqual(self.capture.call_count, 1)
        self.assertFalse(s.quality["can_rescan"])
        self.assertIsNone(s.return_pose)
        self.assertIsNone(s.candidate)
        self.assertIsNone(s.grid)
        self.assertEqual(self.old.views, 3)

    def test_one_extra_for_single_measurement(self):
        self.prepare(dark=2)
        s = self.transfer()
        self.assertEqual(len(s.quality["extra"]), 1, s.error)
        self.assertFalse(s.holes.any())
        self.run_extra()
        self.assertIsNotNone(s.candidate, s.error)
        self.assertEqual(self.capture.call_count, 1)

    def test_no_progress_blocks_repeated_visits(self):
        self.prepare()
        s = self.transfer()
        self.capture.side_effect = self.dark
        self.run_extra()
        self.assertEqual(self.capture.call_count, 2)
        self.assertIn("не улучшила", s.error)
        self.assertFalse(s.quality["can_rescan"])
        self.assertIsNone(s.candidate)
        self.assertIsNone(self.m.guide)

    def test_next_round_is_preview_only_and_releases_camera(self):
        self.prepare()
        m, t = self.m, self.t
        s = self.transfer()
        self.capture.side_effect = lambda *a: (self.good if self.capture.call_count == 1 else self.dark)(*a)
        with patch.object(surface_camera, "KEEP_OPEN", True):
            t.cmd("start", owner=t.owner)
            self.assertTrue(surface_camera._session["keep"])

            def done():
                if m.guiding:
                    m.guide.heartbeat(t.owner)
                return not m.guiding
            self.assertTrue(t.t.ticks(done, 10))
            self.assertIsNotNone(m.guide, s.error or m.surface_notice)
            self.assertFalse(m.guide.active)
            m.tick()
            self.assertFalse(surface_camera._session["keep"])
        self.assertEqual(self.capture.call_count, 2)
        self.assertEqual(len(s.quality["extra"]), 1)
        self.assertEqual(s.extra_rounds, 1)
        self.assertIsNone(s.candidate)
        self.capture.side_effect = self.good
        self.run_extra()
        self.assertEqual(self.capture.call_count, 3)
        self.assertIsNotNone(s.candidate, s.error)

    def test_old_center_cannot_mask_two_useful_new_views(self):
        x, y = np.arange(0., 101., 5.), np.arange(0., 81., 5.)
        mask = np.full((len(y), len(x)), "1")
        mask[3, 5] = mask[13, 15] = "4"
        survey = SimpleNamespace(fp=[[7., -3.], [93., 83.]], start_pose=None)
        extra = scan_extension.centers(survey, x, y, mask, mask == "4", [[0, 0], [100, 80]])
        self.assertEqual(len(extra), 2)
        self.assertNotIn(dict(x=50., y=40.), extra)

    def test_ignore_replaced_frame(self):
        self.prepare(dark=0)
        self.old._retaken = {0: 2}
        self.old.shots[0].t[0] += 10
        s = self.transfer()
        self.assertEqual(s.reuse["original"], [1, 2])
        self.assertIsNotNone(s.candidate, s.error)

    def test_wrong_transform_never_publishes_partial_series(self):
        self.prepare()
        self.old.shots[-1].t[2] += 1
        s = self.transfer()
        self.assertEqual(s.views, 0)
        self.assertIn("Привязка", s.reuse["reason"])
        self.assertIsNone(self.m.guide)

    def test_stop_discards_late_result(self):
        self.prepare()
        m = self.m
        m._reuse_scan(self.old, m._working_pose())
        worker = m._capture_thread
        m.command("stop")
        worker.join(timeout=5)
        self.assertFalse(worker.is_alive())
        m.tick()
        self.assertIsNone(m.scanning)
        self.assertIsNone(m.guide)
        self.assertIsNone(m.survey.reuse)
        self.assertEqual(m.survey.views, 0)
        self.assertEqual(self.moves, self.t.arm.moves)

    def test_pose_change_discards_pending_result(self):
        self.prepare(dark=0)
        m = self.m
        m._reuse_scan(self.old, m._working_pose())
        self.t.arm.p[1] += .5
        m.tick()
        m._capture_thread.join(timeout=5)
        m.tick()
        self.assertIn("Поза", m.survey.reuse["reason"])
        self.assertIsNone(m.survey.candidate)
        self.assertIsNone(m.guide)
        self.assertEqual(self.moves, self.t.arm.moves)

    def test_changed_depth_correction_blocks_start(self):
        self.prepare()
        s = self.transfer()
        self.assertTrue(s.quality["can_rescan"])
        with patch.object(SM.scan_reuse, "flat_id", return_value=b"different"):
            with self.assertRaisesRegex(RuntimeError, "поправка глубины"):
                self.t.cmd("start", owner=self.t.owner)
        self.assertFalse(self.m.guide.active)
        self.capture.assert_not_called()
        self.assertEqual(self.moves, self.t.arm.moves)

    def test_change_during_rebuild(self):
        self.prepare()
        self.calib.return_value = None
        s = self.transfer()
        self.assertEqual(s.views, 0)
        self.assertIn("Привязка", s.reuse["reason"])
        self.assertIsNone(self.m.guide)

    def test_unreachable_preview_retries_without_automatic_start(self):
        self.prepare()
        with patch.object(self.t.arm, "inverse_kin", return_value=None):
            s = self.transfer()
        self.assertIn("достижимы", s.reuse["reason"])
        self.assertIsNone(self.m.guide)
        self.t.cmd("rescan", clearance=40)
        self.assertFalse(self.m.guide.active)
        self.assertFalse(s.reuse["reason"])
        self.assertEqual(self.moves, self.t.arm.moves)
        with patch.object(SM, "tip_flange", return_value=np.array([0, 0, 3.])):
            with self.assertRaises(RuntimeError):
                self.t.cmd("start", owner=self.t.owner)
        self.capture.assert_not_called()
        self.assertEqual(self.moves, self.t.arm.moves)

    def test_calibration_checked_again_at_apply(self):
        self.prepare(dark=0)
        s = self.transfer()
        self.assertIsNotNone(s.candidate)
        self.calib.return_value = None
        with self.assertRaisesRegex(RuntimeError, "Привязка"):
            self.t.cmd("apply")
        self.assertIsNone(s.grid)
