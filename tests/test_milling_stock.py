"""One-view blank detection. No camera SDK or arm."""
from dataclasses import replace
import json
import math
import unittest

import numpy as np

from rawshan.hw.camera.intrinsics import Intrinsics
from rawshan.processes.milling.stock import base_hint, demo_shot, detect
from rawshan.processes.milling.surface_camera import Shot


def frame(angle=0, step=15., tilt=0., noise=0.):
    """Render a 120 × 80 mm rectangle tilted around the camera's y axis."""
    k = Intrinsics(640, 400, 490., 520., 320., 200.)
    v, u = np.ogrid[:k.height, :k.width]
    a, b = math.radians(angle), math.radians(tilt)
    x, y = (u-k.cx)/k.fx, (v-k.cy)/k.fy
    z = 245 / (1 - x*math.tan(b))
    i = z * (x*math.cos(a)/math.cos(b) + y*math.sin(a))
    j = z * (y*math.cos(a) - x*math.sin(a)/math.cos(b))
    depth = np.where((np.abs(i) < 60) & (np.abs(j) < 40), z, z*(1 + step/245/math.cos(b)))
    if noise:
        rng = np.random.default_rng(16)
        depth += rng.normal(0, noise, depth.shape)
        depth[rng.random(depth.shape) < .08] = 0
    return Shot(depth.astype(np.float32), k, np.eye(4), b"")


class TestStock(unittest.TestCase):
    def test_demo_a4_camera_frame(self):
        shot = demo_shot()
        self.assertTrue(shot.jpeg.startswith(b"\xff\xd8"))
        shot.t[:] = 700  # Registration into a previous UCS must never affect detection.
        result = detect(shot)
        json.dumps(result, allow_nan=False)
        self.assertAlmostEqual(result["width_mm"], 297, delta=.6)
        self.assertAlmostEqual(result["height_mm"], 210, delta=.6)
        self.assertAlmostEqual(result["angle_deg"], 4, delta=.15)
        self.assertAlmostEqual(result["tilt_deg"], 2.86, delta=.15)
        self.assertAlmostEqual(result["depth_mm"], 300, delta=.5)
        self.assertAlmostEqual(result["step_mm"], 15, delta=.1)
        self.assertGreater(result["coverage_pct"], 98)
        self.assertTrue(.4 < result["relief_mm"] < .7)
        xyz = np.array(result["corners_camera_mm"])
        self.assertGreater(xyz[:, 2].min(), 280)
        k = shot.intr
        projected = (k.fx, k.fy) * xyz[:, :2]/xyz[:, 2:] + (k.cx, k.cy)
        np.testing.assert_allclose(projected, result["corners_px"], atol=.001)
        np.testing.assert_allclose(np.diff(xyz, axis=0) @ result["normal_camera"], 0., atol=.001)

    def test_perspective_units_and_corner_order(self):
        for angle, tilt, noise in [(0, 0, 0), (12, -14, .12), (-38, 17, .08), (81, 4, .05)]:
            with self.subTest(angle=angle):
                result = detect(frame(angle=angle, tilt=tilt, noise=noise))
                w, h = (120, 80) if angle < 45 else (80, 120)
                self.assertAlmostEqual(result["width_mm"], w, delta=1.)
                self.assertAlmostEqual(result["height_mm"], h, delta=1.)
                self.assertAlmostEqual(result["tilt_deg"], abs(tilt), delta=.2)
                self.assertAlmostEqual(result["angle_deg"], angle if angle < 45 else angle - 90, delta=4)
                bl, br, tr, tl = result["corners_px"]
                self.assertLess(bl[0], br[0])
                self.assertLess(tl[0], tr[0])
                self.assertLess(tl[1], bl[1])
                self.assertLess(tr[1], br[1])

    def test_multiple_foreground_objects(self):
        shot = frame()
        shot.depth[100:180, 475:560] = 243
        with self.assertRaisesRegex(ValueError, "несколько"):
            detect(shot)

    def test_insufficient_contrast(self):
        for step in (0, 1, 4, -10):
            with self.subTest(step=step), self.assertRaises(ValueError):
                detect(frame(step=step))

    def test_operator_guidance_for_board_and_thin_sheet(self):
        with self.assertRaisesRegex(ValueError, "во весь кадр.*5 мм.*UCS"):
            detect(frame(step=0))
        with self.assertRaisesRegex(ValueError, "4,00 мм.*от 5 мм.*UCS"):
            detect(frame(step=4))
        self.assertAlmostEqual(detect(frame(step=5.1))["step_mm"], 5.1, delta=.01)

    def test_operator_guidance_identifies_bad_border_in_camera_frame(self):
        for rows, cols, value, message in [
            (slice(None), slice(8), 0, "глубина слева.*0%.*55%"),
            (slice(8), slice(380), 245, "фон сверху.*40%.*55%"),
            (slice(116, 285), slice(255), 245, "в кадре слева.*четыре кромки"),
            (slice(None), slice(500), 0, "21% кадра.*45%"),
            (slice(147, 266), slice(230, 380), 0, "внутри контура.*80%"),
        ]:
            with self.subTest(message=message):
                shot = frame()
                shot.depth[rows, cols] = value
                with self.assertRaisesRegex(ValueError, message):
                    detect(shot)

    def test_cropped_or_occluded(self):
        for fill, rows, cols in [
            (245, slice(116, 285), slice(None, 255)),  # blank continues outside frame
            (0, slice(None), slice(130, 245)),       # depth loss along entire left edge
            (0, slice(None), slice(201, 206)),       # 5 missing columns mimic a narrower blank
            (0, slice(115, 150), slice(200, 245)),   # missing corner
            (0, slice(147, 266), slice(230, 380)),   # interior missing
            (260, slice(115, 190), slice(200, 302)), # L shape
            (220, slice(140, 180), slice(300, 360)), # another object on the front face
        ]:
            with self.subTest(fill=fill, rows=rows):
                shot = frame()
                shot.depth[rows, cols] = fill
                with self.assertRaises(ValueError):
                    detect(shot)

    def test_invalid_depth_or_sensor(self):
        shot = frame()
        shot.blocked = "Глубина недоступна"
        with self.assertRaisesRegex(ValueError, shot.blocked):
            detect(shot)
        for value in (0., np.inf, np.nan, 850):
            shot = frame()
            shot.depth.fill(value)
            with self.assertRaises(ValueError):
                detect(shot)
        for changes in (dict(fx=0), dict(height=800), dict(cy=math.nan)):
            shot = frame()
            shot.intr = replace(shot.intr, **changes)
            with self.assertRaisesRegex(ValueError, "калибровки"):
                detect(shot)


class TestBaseHint(unittest.TestCase):
    def setUp(self):
        self.result = dict(corners_camera_mm=[[-60, 40, 245], [60, 40, 245],
                                               [60, -40, 245], [-60, -40, 245]],
                           normal_camera=[0., 0., -1.])
        self.calibration = np.eye(4), np.eye(4)
        self.pose = [100, -20, 500, 180, 0, 0]

    def test_table_full_handeye_chain(self):
        he, cd = self.calibration
        he[:3, :3] = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]
        he[:3, 3] = [12, 0, 0]
        cd[:3, :3] = he[:3, :3].T
        cd[:3, 3] = [4, 6, 2]
        hint = base_hint(self.result, self.pose, self.calibration)
        json.dumps(hint, allow_nan=False)
        self.assertEqual(hint["kind"], "table")
        self.assertEqual(hint["reference"], "table")
        self.assertAlmostEqual(hint["angle_deg"], 0.)
        np.testing.assert_allclose(hint["normal_base"], [0, 0, 1], atol=1e-8)
        np.testing.assert_allclose(hint["corners_base_mm"][0], [46, -64, 253])
        self.assertEqual(hint["corner_indices"], [0, 1, 2, 3])

    def test_camera_roll_swaps_sides(self):
        self.pose[5] = 115
        hint = base_hint(self.result, self.pose, self.calibration)
        self.assertAlmostEqual(hint["angle_deg"], 25.)
        self.assertEqual(hint["corner_indices"], [3, 0, 1, 2])
        self.assertEqual((hint["width_mm"], hint["height_mm"]), (80., 120.))

    def test_wall_and_inclined_follow_part_axes(self):
        for rx, kind, reference, inclination in [
            (-90, "wall", "wall", 90), (-120, "inclined", "wall", 60),
            (150, "inclined", "table", 30),
        ]:
            with self.subTest(rx=rx):
                self.pose[3] = rx
                hint = base_hint(self.result, self.pose, self.calibration)
                self.assertEqual((hint["kind"], hint["reference"]), (kind, reference))
                self.assertAlmostEqual(hint["inclination_deg"], inclination)
                self.assertAlmostEqual(hint["angle_deg"], 0.)
        self.pose[3] = -90
        hint = base_hint(detect(frame(angle=18)), self.pose, self.calibration)
        self.assertEqual(hint["kind"], "wall")
        self.assertAlmostEqual(hint["angle_deg"], -18., delta=.2)
        np.testing.assert_allclose(hint["normal_base"], [0, -1, 0], atol=1e-8)

    def test_invalid_pose_geometry_and_calibration(self):
        for pose in (None, [], [0]*5, [np.nan]*6, [0]*6):
            with self.subTest(pose=pose), self.assertRaises(ValueError):
                base_hint(self.result, pose, self.calibration)
        for result in (None, {}, dict(self.result, normal_camera=[0, 1, 0]),
                       dict(self.result, corners_camera_mm=[[0., 1., 240.]]*4)):
            with self.subTest(result=result), self.assertRaises(ValueError):
                base_hint(result, self.pose, self.calibration)
        reflection = np.diag([-1., 1., 1., 1.])
        for calibration in (None, (), (np.eye(3), np.eye(3)), (np.eye(4), np.zeros((4,4))),
                            (reflection, reflection), (np.eye(4), np.diag([1, 1, 1, 0]))):
            with self.subTest(calibration=calibration), self.assertRaises(ValueError):
                base_hint(self.result, self.pose, calibration)


if __name__ == "__main__":
    unittest.main()
