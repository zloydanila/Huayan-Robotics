"""Known shifts and rejection cases for the offline plane diagnostic."""
from contextlib import redirect_stdout
import io
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import cv2
import numpy as np

spec = importlib.util.spec_from_file_location(
    "plane_probe", Path(__file__).resolve().parents[1] / "setup/mac/ferret_plane.py")
plane = importlib.util.module_from_spec(spec)
spec.loader.exec_module(plane)


class PlaneProbeTest(unittest.TestCase):
    def setUp(self):
        self.left = cv2.GaussianBlur(np.random.default_rng(42).integers(
            0, 256, (800, 1280), dtype=np.uint8), (5, 5), 1)
        self.profile = p = Mock()
        p.get_intrinsic.return_value = SimpleNamespace(
            width=1280, height=800, fx=956.294373, fy=956.294373, cx=643.526733, cy=395.565033)
        p.get_extrinsic_to.return_value = SimpleNamespace(
            transform=np.array([-74.95516, 0., 0.]), rot=np.eye(3))
        self.geom = plane.geometry(p, p)

    def test_subpixel_plane(self):
        for distance in (200, 250, 300):
            shift = self.geom[0]/distance
            right = cv2.warpAffine(self.left, np.float32([[1, 0, -shift], [0, 1, 0]]), (1280, 800))
            z, err, points, dy = plane.evaluate(self.left, right, self.geom)
            self.assertAlmostEqual(z, distance, delta=.15)
            self.assertLess(err, .1)
            self.assertGreater(points, 80)
            self.assertLess(dy, .1)

    def test_missing_or_inconsistent_geometry(self):
        self.profile.get_extrinsic_to.return_value.transform[:] = 0
        with self.assertRaises(RuntimeError):
            plane.geometry(self.profile, self.profile)

    def test_wrong_sign_duplicate_off_row_and_flat(self):
        for right in (np.roll(self.left, 275, axis=1), self.left,
                      np.roll(self.left, (5, -280), axis=(0, 1)), np.zeros_like(self.left)):
            with self.assertRaises(ValueError):
                plane.evaluate(self.left, right, self.geom)

    def test_wide_vertical_search_is_diagnostic_only(self):
        for right, message in ((np.roll(self.left, (24, -285), axis=(0, 1)), "+24.00 px"),
                               (np.zeros_like(self.left), "контрастных участков 0%")):
            output = io.StringIO()
            with redirect_stdout(output), self.assertRaisesRegex(RuntimeError, "не выдана"):
                plane.report([(self.left, right)] * 5, self.geom)
            self.assertIn(message, output.getvalue())
            self.assertNotIn("Оценка Z в центре", output.getvalue())
