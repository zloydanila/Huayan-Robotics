"""Stationary synthetic depth, manual probes and end-to-end wall trajectories."""
import json
import math
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

import test_milling_machine as fixture
from rawshan.processes.milling import surface_camera as camera, ucs as U
from rawshan.processes.milling.surface import Grid, Survey
from rawshan.processes.milling.twist import CHORD_ERROR_MM


def shot():
    depth = np.full((220, 320), 250.)
    intr = SimpleNamespace(cx=25, cy=180, fx=1250., fy=1250.)
    return camera.Shot(depth, intr, np.diag([1., -1., -1., 1.]), b"preview")


class GeometryTest(unittest.TestCase):
    def test_refine_shifted_saddle(self):
        z = np.array([[0, 1, 0], [1, 0, 1], [0, 1, 0]])
        corr = Grid([-10, 0, 10], [1, 11, 21], z)
        path = corr.refine([(0, 0, 0), (20, 20, -1)], [-10, 1, 0])
        self.assertIn((10, 10, -.5), path)
        self.assertEqual(corr.max_dz, 1)
        for a, b in zip(path, path[1:]):
            f = lambda p: corr(p[0]-10, p[1]+1)
            self.assertLessEqual(abs(f(np.mean([a, b], axis=0))-(f(a)+f(b))/2), CHORD_ERROR_MM+1e-8)
        with self.assertRaisesRegex(RuntimeError, "За картой"):
            corr(10.01, 11)

    def test_reject_steep_and_missing(self):
        for h in (np.nan, np.inf, 6.2, 1.9):
            with self.assertRaises(RuntimeError):
                Grid([0, 10], [0, 10], np.array([[0., 0.], [0., h]]))

    def test_wall_projection(self):
        ucs = [500, 0, 100, *U.rpy(np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]]))]
        pose = [400, 0, 100, 0, 90, 0]
        t = camera.transform_for(ucs, pose, (np.eye(4), np.eye(4)))
        q = t @ [5, 6, 250, 1]
        np.testing.assert_allclose(q[:3], U.to_ucs(ucs, [650, 6, 95]), atol=1e-6)
        with self.assertRaises(RuntimeError):
            camera.transform_for(ucs, pose, None)
        with self.assertRaises(RuntimeError):
            camera.transform_for([0]*6, [0]*6, (np.eye(4), np.eye(4)))

    def test_old_hand_eye_reports_side_view_before_opening_usb(self):
        with self.assertRaisesRegex(RuntimeError, r"90.0°"):
            camera.transform_for([0]*6, [0,0,0,90,0,0], (np.eye(4), np.eye(4)))

    def test_average_stability(self):
        class Fake:
            n = 0

            def read(self, timeout_ms):
                self.n += 1
                return SimpleNamespace(depth_mm=[[250.2, 0, 200+10*self.n]], ir_gray=np.ones((1, 3)))
        cancel = threading.Event()
        d, _ = camera.average(Fake(), cancel, frames=5, warmup=0)
        np.testing.assert_allclose(d, [[250.2, 0, 0]])
        cancel.set()
        with self.assertRaises(RuntimeError):
            camera.average(Fake(), cancel)

    def test_coverage_overlap_and_registration(self):
        prog = SimpleNamespace(moves=[SimpleNamespace(pts=[[0, 0], [50, 30]])])
        s = Survey("auto", 3, prog, "digest", [0]*3, [[0, 0, 0], None, None, None])
        a = shot()
        a.depth[:, 170:] = 0
        with self.assertRaises(RuntimeError):
            s.add_view(a, (1, 200, 80))
        s.add_view(a, (1, 25, 180))
        self.assertGreater(s.missing, 0)
        self.assertIsNone(s.target())
        bad = shot()
        bad.t[2] += .6
        with self.assertRaisesRegex(RuntimeError, "расходятся"):
            s.add_view(bad)
        self.assertEqual(s.views, 1)
        s.add_view(shot())
        self.assertEqual(s.missing, 0)
        s.touch([25., 15., .7])
        self.assertIn("UCS 1", s.error)
        self.assertIsNone(s.candidate)


class SurfaceTest(unittest.TestCase):
    def setUp(self):
        self.t = fixture.MachineTest()
        self.t.setUp()
        self.addCleanup(self.t.tearDown)
        self.t.wall(0.)
        self.m = self.t.m

    def cmd(self, name, **args):
        self.m.command("surface_"+name, rev=self.m.surface_rev, **args)
        json.dumps(self.m.snapshot(), allow_nan=False)

    def touch(self, z):
        x, y = self.m.survey.target()
        self.t.arm.p[:3] = (500-z, -x, 100+y)
        self.cmd("touch")

    def scan(self):
        self.cmd("mode", mode="auto")
        with patch.object(camera, "capture", return_value=shot()):
            self.cmd("scan")
            self.assertTrue(self.t.ticks(lambda: self.m.scanning is None, 2))
        self.cmd("anchor", n=1, u=25, v=180)

    def test_wall_precise_check_run_and_undo(self):
        self.cmd("mode", mode="precise")
        self.assertIsNone(self.m.check)
        self.assertEqual(self.m.survey.missing, 8)
        with self.assertRaises(RuntimeError):
            self.m.command("check")
        with self.assertRaises(RuntimeError):
            self.cmd("touch")
        while self.m.survey.target():
            x, y = self.m.survey.target()
            self.touch(1. if x == 25 and y == 0 else 0.)
        self.cmd("apply")
        self.assertAlmostEqual(self.m._zcorr()(25, 0), 1.)
        self.m.command("check")
        self.assertTrue(self.t.ticks(lambda: self.m.check is not None, 3))
        self.m.command("run", lift=10)
        cmds = self.m.job["cmds"]
        self.assertEqual(cmds[0]["approach"], "отход")
        self.assertLess(cmds[0]["to"][0], 500)
        self.assertTrue(any(math.dist(c["to"][:3], [490, -25, 100]) < .001 for c in cmds))
        with self.assertRaises(RuntimeError):
            self.cmd("undo")
        self.m.stop()
        self.cmd("undo")
        self.assertIsNone(self.m.check)
        self.assertFalse(self.m.snapshot()["surface"]["ready"])

    def test_auto_check_error_recovery_stale_and_disconnect(self):
        self.scan()
        self.touch(.25)
        self.touch(1.)
        self.assertIn("расходится", self.m.survey.error)
        with self.assertRaises(RuntimeError):
            self.cmd("apply")
        self.cmd("undo")
        old = self.m.surface_rev
        self.touch(.26)
        with self.assertRaises(RuntimeError):
            self.m.command("surface_undo", rev=old)
        self.touch(.12)
        self.touch(.29)
        self.cmd("apply")
        self.assertAlmostEqual(self.m._zcorr()(50, 30), .25)
        self.m.ucs_save("wall")
        self.m.command("check")
        self.assertTrue(self.t.ticks(lambda: self.m.check is not None, 3))
        self.m.command("run", lift=10)
        self.assertTrue(any(abs(c["to"][0]-490.75) < .001 for c in self.m.job["cmds"]))
        self.m.stop()
        self.m.on_disconnect()
        self.m.ucs_load("wall")
        self.assertFalse(self.m.snapshot()["surface"]["ready"])

    def test_combined_rapid_does_not_reverse_along_grid(self):
        fixture.P.save("sq.nc", "G0 X50 Y30 Z5\nG1 Z-1 F300\nG1 X0 Y0\nG0 Z5\nM30")
        self.cmd("mode", mode="precise")
        while self.m.survey.target():
            self.touch(.3)
        self.cmd("apply")
        self.t.arm.p[:3] = 499., -55., 137.
        self.m.command("check")
        self.assertTrue(self.t.ticks(lambda: self.m.check is not None, 3))
        self.m.command("run", lift=10)
        cmds = self.m.job["cmds"]
        rapid = [c for c in cmds if c["line"] == 1]
        self.assertEqual(len(rapid), 1)
        self.assertEqual(rapid[0]["to"][:3], (484.7, -50., 130.))
        self.assertEqual(cmds[0]["approach"], "отход")
        self.assertLessEqual(cmds[0]["to"][0], 479.7)

    def test_abort_during_capture(self):
        for stop in (True, False):
            self.cmd("mode", mode="auto")
            with patch.object(camera, "capture", side_effect=lambda u, p, c: c.wait(2)):
                self.cmd("scan")
                event = self.m.scanning[1]
                with self.assertRaises(RuntimeError):
                    self.cmd("mode", mode="fast")
                if stop:
                    self.m.command("stop")
                else:
                    self.t.arm.p[0] += .2
                    self.m.tick()
                self.assertTrue(event.is_set())
                self.assertIsNone(self.m.scanning)
                self.assertIsNone(self.m.survey.shot)

    def test_cannot_apply_collected_map_to_replaced_program(self):
        self.cmd("mode", mode="precise", size=3)
        while self.m.survey.target():
            self.touch(.1)
        self.assertIsNotNone(self.m.survey.candidate)
        fixture.P.save("sq.nc", fixture.ARCS)
        with self.assertRaisesRegex(RuntimeError, "Программа изменилась"):
            self.cmd("apply")
        self.assertIsNone(self.m.survey)
        self.assertFalse(self.m.snapshot()["surface"]["ready"])
        self.assertEqual(self.m.surface_method, "precise")

    def test_loading_fast_ucs_restores_surface_method(self):
        self.m.ucs_save("flat")
        self.cmd("mode", mode="auto")
        self.m.ucs_load("flat")
        self.assertEqual(self.m.surface_method, "fast")
        self.assertIsNone(self.m.survey)

    def test_timeout_does_not_reopen_busy_camera_or_reuse_late_frame(self):
        self.cmd("mode", mode="auto")
        release = threading.Event()
        with patch.object(camera, "capture", side_effect=lambda *a: release.wait(5) and shot()) as capture:
            self.cmd("scan")
            _, cancel, result = self.m.scanning
            try:
                self.m._scan_deadline = -1
                self.m.tick()
                self.assertIsNone(self.m.scanning)
                self.assertTrue(cancel.is_set())
                self.assertIn("30 с", self.m.surface_notice)
                with self.assertRaisesRegex(RuntimeError, "ещё завершается"):
                    self.cmd("scan")
            finally:
                release.set()
                result.result(timeout=2)
            self.m.tick()
            self.assertIsNone(self.m.survey.shot)
            self.cmd("scan")
            self.assertTrue(self.t.ticks(lambda: self.m.scanning is None, 2))
            self.assertIsNotNone(self.m.survey.shot)
            self.assertEqual(capture.call_count, 2)

    def test_zero_and_digest(self):
        self.t.arm.p[:3] = (499., -3., 102.)
        self.m.zero_here(x=3, y=2, z=1)
        self.cmd("mode", mode="precise", size=5)
        for _ in range(25):
            self.touch(.5)
        with self.assertRaisesRegex(RuntimeError, "ноль Z"):
            self.cmd("apply")
        self.cmd("apply", reset_z=1)
        self.assertEqual(self.m.zero, [3., 2., 0.])
        fixture.P.save("sq.nc", fixture.ARCS)
        with self.assertRaisesRegex(RuntimeError, "изменилась"):
            self.m.command("check")
        self.m.zero_reset()
        self.assertIsNone(self.m.survey)
        with self.assertRaises(RuntimeError):
            self.m.command("check")
        self.cmd("mode", mode="fast")
        self.assertIs(self.m._zcorr(), self.m.twist)
