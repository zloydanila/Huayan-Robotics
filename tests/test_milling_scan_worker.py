"""Ferret без подключения к оборудованию. Реальный обмен с дочерним Python."""
from contextlib import contextmanager
import subprocess
import sys
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

import test_milling_scan as scans
from rawshan.processes.milling import scan_worker, surface_camera, scan_map as SM

FAKE = """
import numpy as np
from rawshan.processes.milling import scan_worker, surface_camera
from rawshan.hw.camera.intrinsics import Intrinsics
def fake(ucs, pose, cancel, raw):
    assert raw and ucs is None and pose is None
    print("SDK diagnostic on stdout",flush=True)
    k=Intrinsics(1280,800,956.,956.,635.,395.)
    return surface_camera.Shot(np.full((800,1280), 250.125, np.float32), k, np.eye(4),
                               b'preview', info='24/24', blocked='no IR')
surface_camera.capture = fake
scan_worker._worker()
"""


class WorkerTest(unittest.TestCase):
    @contextmanager
    def child(self, code):
        popen = subprocess.Popen

        def start(cmd, **kwargs):
            self.assertEqual(cmd[-2:], ["-m", "rawshan.processes.milling.scan_worker"])
            self.proc = popen([sys.executable, "-B", "-c", code], **kwargs)
            return self.proc
        with patch.object(scan_worker.subprocess, "Popen", side_effect=start):
            yield

    def test_native_output_and_parent_registration(self):
        t = np.eye(4)
        t[:3, 3] = [-120., 45., 91.]
        with (self.child(FAKE),
              patch.object(surface_camera, "os", SimpleNamespace(name="nt")),
              patch.object(surface_camera, "KEEP_OPEN", False),
              patch.object(surface_camera, "transform_for", return_value=t),
              patch("rawshan.calib.to_base.calibration", return_value=None)):
            shot = surface_camera.capture([0.]*6, [0.]*6, threading.Event())
        self.assertEqual(shot.depth.shape, (800,1280))
        self.assertTrue((shot.depth == 250.125).all())
        self.assertEqual(shot.intr.fx, 956.)
        np.testing.assert_array_equal(shot.t, t[:3, 3])
        self.assertEqual((shot.info, shot.blocked, shot.jpeg), ("24/24", "no IR", b"preview"))

    def test_bad_reply_and_crash(self):
        for code, text in [('print("noise")', "Повреждённый"), ('raise SystemExit(22)', '0x00000016'),
                           (FAKE.replace('956.,956.', '0.,956.'), "Повреждённый")]:
            with self.child(code), self.assertRaisesRegex(RuntimeError, text):
                scan_worker.isolated(threading.Event(), np.eye(4))

    def test_hung_sdk_can_be_cancelled_or_timed_out(self):
        for stop in [True, False]:
            cancel = threading.Event()
            with self.child("import time;time.sleep(30)"), patch.object(scan_worker, "TIMEOUT", 2 if stop else .2):
                if stop:
                    timer = threading.Timer(.25, cancel.set)
                    timer.start()
                    self.addCleanup(timer.cancel)
                with self.assertRaisesRegex(RuntimeError, "отменена" if stop else "не ответил"):
                    scan_worker.isolated(cancel, np.eye(4))
                self.assertIsNotNone(self.proc.poll())


class ScanLoop(unittest.TestCase):
    def setUp(self):
        self.t = t = scans.ScanTest()
        self.addCleanup(t.doCleanups)
        t.setUp()
        t.go_start()
        t.cmd("mode", mode="scan")
        self.m = t.m
        self.enterContext(patch.object(surface_camera, "capture", side_effect=t.capture(.01)))

    def test_slow_second_projection_with_live_heartbeat_finishes_walk(self):
        original = SM.ScanSurvey.project_shot

        def slow(survey, shot, pose):
            if survey.views == 1:
                time.sleep(SM.G.HEARTBEAT + .15)
            return original(survey, shot, pose)

        with patch.object(SM.ScanSurvey, "project_shot", slow):
            home = self.t.auto_scan(self.t.capture(.01))
        self.assertGreater(self.m.survey.views, 2)
        self.assertIsNotNone(self.m.survey.candidate, self.m.surface_notice)
        self.assertIsNone(self.m.survey.grid)
        np.testing.assert_allclose(self.t.arm.p, home, atol=1e-6)

    def test_last_pose_check_rejects_drift_after_projection(self):
        self.t.cmd("scan")
        self.m._capture_thread.join(3)
        self.assertTrue(self.m.scanning[2].done())
        shifted = list(self.t.arm.p)
        shifted[0] += .2
        with patch.object(self.m, "_scan_pose", return_value=shifted):
            self.m.tick()
        self.assertEqual(self.m.survey.views, 0)
        self.assertIn("сместилась", self.m.surface_notice)
        self.assertFalse(self.t.arm.moves)

    def test_slow_projection_does_not_block_controller_or_publish_after_stop(self):
        entered, release = threading.Event(), threading.Event()
        original = SM.ScanSurvey.project_shot

        def slow(survey, shot, pose):
            entered.set()
            release.wait(4)
            return original(survey, shot, pose)

        with (patch.object(SM.ScanSurvey, "project_shot", slow),
              patch.object(SM.ScanSurvey, "_save") as save):
            self.t.cmd("scan")
            try:
                self.assertTrue(entered.wait(2))
                before = time.monotonic()
                self.m.tick()
                self.assertLess(time.monotonic()-before, 1.)
                self.assertIsNotNone(self.m.scanning)
                self.assertEqual(self.m.survey.views, 0)
                self.m.stop()
            finally:
                release.set()
                self.m._capture_thread.join(3)
        save.assert_not_called()
        self.assertFalse(self.m._capture_thread.is_alive())
        self.m.tick()
        self.assertEqual(self.m.survey.views, 0)
        self.assertFalse(self.m.survey.H)
        self.assertIsNone(self.m.survey.grid)
        self.assertFalse(self.t.arm.moves)

    def test_no_next_frame_if_page_lost_after_frame_zero(self):
        self.t.cmd("scan")
        self.assertTrue(self.t.t.ticks(lambda: self.m.scanning is None, 3))
        self.t.cmd("plan", clearance=20)
        self.t.cmd("start",owner=self.t.owner)
        guide = self.m.guide
        guide.last_seen -= 3
        self.m.survey.quality["edge_error"] = "предварительная оценка"
        self.m.tick()
        self.assertIsNone(self.m.guide)
        self.assertFalse(self.t.arm.moves)
        reason = self.m.survey.quality["interrupted"]
        self.assertGreaterEqual(reason["heartbeat_age_s"], 3.)
        self.assertIn("Нет сигнала", reason["reason"])
        self.assertNotIn("СТОП", reason["reason"])
        self.assertIsNone(self.m.survey.candidate)
        self.assertFalse(self.m.survey.can_control)

    def test_stop_reason_survives_in_report(self):
        self.t.cmd("scan")
        self.assertTrue(self.t.t.ticks(lambda: self.m.scanning is None, 3))
        self.t.cmd("plan", clearance=20)
        self.t.cmd("start",owner=self.t.owner)
        self.m.stop()
        reason = self.m.snapshot()["surface"]["scan"]["quality"]["interrupted"]["reason"]
        self.assertIn("СТОП", reason)
        self.assertNotIn("связь", reason)
