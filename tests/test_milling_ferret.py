"""Stationary milling camera. No camera, controller or changes to calibration files."""
import importlib.util
import sys
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

import test_milling_machine as fixture
import test_milling_surface as depth
from rawshan.processes.milling import surface_camera as cam


class CaptureTest(unittest.TestCase):
    def test_ir_and_depth_without_color(self):
        # Load the camera wrapper against a minimal SDK. No context or USB is opened.
        sdk = Mock()
        sdk.OBSensorType.DEPTH_SENSOR = 1
        sdk.OBSensorType.IR_SENSOR = 2
        path = Path(__file__).resolve().parents[1] / "rawshan/hw/camera/ferret_camera.py"
        spec = importlib.util.spec_from_file_location("ferret_test_camera", path)
        driver = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, {"pyorbbecsdk": sdk, "ahrs.filters": Mock()}):
            spec.loader.exec_module(driver)
            device = sdk.Context().query_devices().get_device_by_index(0)
            sensors = device.get_sensor_list()
            sensors.get_count.return_value = 2
            profiles = []
            for typ, fmt in ((1, sdk.OBFormat.Y16), (2, sdk.OBFormat.Y8)):
                sensor = Mock()
                sensor.get_type.return_value = typ
                stream = sensor.get_stream_profile_list()
                stream.get_count.return_value = 1
                video = stream.get_stream_profile_by_index(0).as_video_stream_profile()
                video.get_format.return_value = fmt
                video.get_width.return_value = 1280
                video.get_height.return_value = 800
                video.get_fps.return_value = 30  # 20 absent, common fallback
                profiles.append(sensor)
            sensors.get_sensor_by_index.side_effect = profiles
            with driver.FerretCamera(surface_only=True) as camera:
                self.assertEqual(sdk.Config().enable_stream.call_count, 2)
                frames = camera.pipeline.wait_for_frames.return_value
                d, ir = frames.get_depth_frame(), frames.get_ir_frame()
                for frame in (d, ir):
                    frame.get_width.return_value = 2
                    frame.get_height.return_value = 1
                d.get_depth_scale.return_value = .05
                d.get_data.return_value = np.array([4000, 5000], dtype=np.uint16)
                ir.get_data.return_value = bytes([11, 42])
                f = camera.read()
                np.testing.assert_allclose(f.depth_mm, [[250., 200.]])
                np.testing.assert_array_equal(f.ir_gray, [[42, 11]])
                frames.get_color_frame.assert_not_called()
            camera.pipeline.stop.assert_called_once()

    def test_split_streams_and_no_color(self):
        fake = Mock()
        fake.read.side_effect = [
            SimpleNamespace(depth_mm=[[201., 0]], ir_gray=None),
            SimpleNamespace(depth_mm=None, ir_gray=[[24, 55]])] * 3
        stats = {}
        d, ir = cam.average(fake, threading.Event(), frames=3, warmup=0, stats=stats)
        self.assertFalse(stats["blocked"])
        self.assertIn("50.0%", stats["info"])
        np.testing.assert_allclose(d, [[201, 0]])
        np.testing.assert_allclose(ir, [[24, 55]])

    def test_diagnostic_only_for_missing_or_unstable_stream(self):
        for d, ir in ((None, [[42, 55]]), ([[200, 201]], None), ([[0, 0]], [[90, 42]])):
            fake, stats = Mock(), {}
            fake.read.return_value = SimpleNamespace(depth_mm=d, ir_gray=ir)
            with patch.object(cam, "time") as clock:
                clock.monotonic.side_effect = [0, 0, 0, 1, 1, 11]
                z, image = cam.average(fake, threading.Event(), frames=2, warmup=0, stats=stats)
            self.assertTrue(stats["blocked"])
            jpeg = cam._preview(z, image)
            self.assertTrue(jpeg.startswith(b"\xff\xd8"))
            shot = cam.Shot(z, None, np.eye(4), jpeg, **stats)
            with self.assertRaises(RuntimeError):
                shot.point(0, 0)
            with self.assertRaises(RuntimeError):
                shot.sample([0, 1], [0, 1], np.zeros(3))

    def test_no_stream_reports_timeout(self):
        fake = Mock()
        fake.read.return_value = None
        with patch.object(cam, "time") as clock:
            clock.monotonic.side_effect = [0, 0, 15]
            with self.assertRaisesRegex(RuntimeError, "нет кадров ИК и глубины"):
                cam.average(fake, threading.Event())


class MarkDepthTest(unittest.TestCase):
    """Жирная метка без глубины: высота -- по плоскости кольца вокруг неё."""
    intr = SimpleNamespace(fx=480., fy=480., cx=160., cy=100.)

    def shot(self, hole=6, side=None):
        v, u = np.indices((200, 320), dtype=float)
        z = 250. + .05*(u-160) - .03*(v-100)          # наклонная ровная площадка
        z[(abs(u-150) <= hole) & (abs(v-90) <= hole)] = 0     # дыра под крестиком
        if side:
            z[:, :150-side] = 0
        return cam.Shot(z.astype(np.float32), self.intr, np.eye(4), b"")

    def test_hole_under_mark_takes_ring_plane(self):
        p = self.shot().point(150, 90)
        z = 250. + .05*(150-160) - .03*(90-100)
        np.testing.assert_allclose(p, [(150-160)*z/480, (90-100)*z/480, z], atol=1e-3)

    def test_plain_surface_unchanged(self):
        s = self.shot(hole=-1)
        np.testing.assert_allclose(s.point(150, 90)[2], 250. - .5 + .3, atol=.02)

    def test_no_extrapolation_from_one_side_or_rough_ring(self):
        with self.assertRaisesRegex(RuntimeError, "нет устойчивой глубины"):
            self.shot(side=-8).point(150, 90)           # слева от метки глубины нет
        s = self.shot()
        s.depth[::2, ::2] += 5.                         # неровное кольцо
        with self.assertRaisesRegex(RuntimeError, "нет устойчивой глубины"):
            s.point(150, 90)


class SurveyTest(unittest.TestCase):
    def setUp(self):
        t = self.t = fixture.MachineTest()
        t.setUp()
        self.addCleanup(t.tearDown)
        t.wall(0.)
        self.m = t.m
        self.cmd("mode", mode="auto")

    def cmd(self, name, **args):
        self.m.command("surface_"+name, rev=self.m.surface_rev, **args)

    def scan(self, effects, marks=False):
        with patch.object(cam, "capture", side_effect=effects) as capture:
            self.cmd("scan", marks=marks)
            self.assertTrue(self.t.ticks(lambda: self.m.scanning is None, 2))
            return capture

    def test_first_bad_calibration_requires_three_marks(self):
        raw = depth.shot()
        raw.R = np.eye(3)
        capture = self.scan([cam.CalibrationError("89.6°"), raw])
        self.assertEqual(capture.call_count, 2)
        self.assertTrue(capture.call_args.kwargs["raw"])
        s = self.m.survey
        self.assertTrue(s.mark_mode)
        self.assertIn("89.6", self.m.surface_notice)
        self.assertEqual(s.views, 0)
        with self.assertRaises(RuntimeError):
            self.cmd("anchor", n=1, u=25, v=180)
        self.assertIsNone(s.registration)
        self.assertFalse(self.t.arm.moves)

    def test_no_retry_after_usb_error_or_existing_registration(self):
        capture = self.scan([RuntimeError("USB")])
        self.assertEqual(capture.call_count, 1)
        self.assertIsNone(self.m.survey.shot)
        self.assertIn("USB", self.m.surface_notice)
        first = depth.shot()
        first.depth[:, 170:] = 0
        self.scan([first])
        self.cmd("anchor", n=1, u=25, v=180)
        capture = self.scan([cam.CalibrationError("угол")])
        self.assertEqual(capture.call_count, 1)
        self.assertEqual(self.m.survey.views, 1)
        self.assertFalse(self.m.survey.mark_mode)
        self.assertIsNone(self.m.survey.shot)

    def test_preview_not_a_measurement(self):
        first = depth.shot()
        first.info, first.blocked = "ИК 24/24", "Нет глубины"
        self.scan([first], marks=True)
        s = self.m.snapshot()["surface"]
        self.assertTrue(s["image"] and s["preview_only"])
        self.assertEqual(s["frame_info"], "ИК 24/24")
        with self.assertRaisesRegex(RuntimeError, "Нет глубины"):
            self.cmd("anchor", pixels=[[25,180],[225,180],[25,20]])
        self.assertIsNone(self.m.survey.registration)
        self.assertEqual(self.m.survey.views, 0)
        self.assertIsNone(self.m.survey.candidate)
