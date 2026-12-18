"""Расширение UCS после примерки. Виртуальная стена, контроллер и Ferret."""
from copy import deepcopy
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

import test_milling_scan as fixture
from test_milling_scan_placement import place
from rawshan.processes.milling import surface_camera, ucs as U


def camera_calibration():
    # Камера на 100 мм позади фланца, оптическая ось совпадает с осью фрезы.
    he = np.eye(4)
    he[2, 3] = -100.
    return he, np.eye(4)


def flat_shot(ucs, pose, width=60, height=80):
    """Фланец на +150 мм, плоскость на глубине 250 мм, один пиксель на мм.
    На стене горизонталь сенсора направлена вдоль −Y детали, поле 80×60 мм.
    """
    intr = SimpleNamespace(width=width, height=height, fx=250., fy=250., cx=width/2, cy=height/2)
    transform = surface_camera.transform_for(ucs, pose, camera_calibration())
    return surface_camera.Shot(np.full((height, width), 250., np.float32), intr, transform, b"")


def capture(ucs, pose, cancel):
    return flat_shot(ucs, pose)


class ExtensionTest(unittest.TestCase):
    def setUp(self):
        self.t = t = fixture.ScanTest()
        self.addCleanup(t.doCleanups)
        t.setUp()
        self.enterContext(patch("rawshan.calib.to_base.calibration", return_value=camera_calibration()))
        self.capture = self.enterContext(patch.object(surface_camera, "capture", side_effect=capture))
        self.m = m = t.m
        t.go_start()
        m.zero = [0., 0., .35]
        t.cmd("mode", mode="scan")
        m.ucs_save("original")
        self.before = deepcopy(self.coordinates())
        self.s = s = m.survey
        # В тестах отдельных отказов place() подставляет заданные матрицы высот.
        # Для переноса всегда остаются исходные кадры с действительной геометрией.
        pose = list(m._scan_pose())
        for _ in range(2):
            s.add_shot(flat_shot(s.ucs, pose), pose)
        s.return_pose = pose

    def coordinates(self):
        m = self.m
        return dict(ucs=m.ucs, points=m.points, poses=m.point_poses, fixed=m.fixed_rpy,
                    zero=m.zero, twist=m.twist.to_dict(), name=m.ucs_name, saved=m._store["ucs"],
                    seq=m.touch_seq, axes=m.part_axes, axes_rev=m.axes_rev)

    def stage(self, status):
        f = self.s.quality.get("placement") or {}
        ext = f.get("extension") or {}
        self.assertEqual(ext.get("status"), status, (ext, self.t.t.last()))
        self.assertEqual(self.s.quality["state"], "blocked")
        self.assertIsNone(self.s.candidate)
        self.assertIsNone(self.s.grid)
        return ext

    def begin(self):
        t = self.t
        before = list(t.arm.moves)
        t.cmd("extend", clearance=20)
        self.assertEqual(before, t.arm.moves)
        t.cmd("extend_start", owner=t.owner)

    def contact(self, steps=()):
        t = self.t
        t.pump_guide_until_wait()
        xyz = U.to_ucs(self.m.ucs, t.arm.p[:3])
        self.assertAlmostEqual(xyz[2], 12.)
        for step in (-2.,) * 6 + steps:
            t.cmd("step", owner=t.owner, step=step)
            t.pump_guide_until_wait()
        t.cmd("next", owner=t.owner)
        return xyz[:2]

    def touches(self, adjustments=None):
        ext = self.stage("touch")
        self.begin()
        for p in ext["targets"]:
            xy = self.contact((adjustments or {}).get(p["n"], ()))
            np.testing.assert_allclose(xy, p["xy"], atol=1e-6)
            self.assertEqual(self.coordinates(), self.before)
        self.t.pump_guide()
        self.stage("confirm")
        self.assertEqual(self.coordinates(), self.before)
        self.assertGreaterEqual(U.to_ucs(self.m.ucs, self.t.arm.p[:3])[2], 19.99)

    def test_fill_missing_strip_then_touch_and_confirm(self):
        t, m, s = self.t, self.m, self.s
        f = place(s, lambda x, y: y <= 0, wide=True, omit=lambda x, y: y > 90)
        self.assertEqual(f["target"], [0., 10.])
        extra = self.stage("rescan")["extra"]
        self.assertTrue(extra)
        self.begin()
        t.pump_guide()
        self.assertEqual(self.capture.call_count, len(extra))
        self.assertEqual(s.views, 2 + len(extra))
        np.testing.assert_allclose(t.arm.p, s.start_pose, atol=1e-6)
        self.assertEqual(self.coordinates(), self.before)
        ext = self.stage("touch")
        self.assertEqual({q["n"] for q in ext["targets"]}, {3, 4})
        self.assertEqual(ext["bounds"], [0., 10., 100., 90.])
        self.touches({3: (.5,)})
        moves = list(t.arm.moves)
        rev = m.surface_rev
        m.check, m.resume_at, m._confirm = dict(digest=s.digest), 9, object()
        t.cmd("expand", x=0., y=10.)
        self.assertTrue(t.t.ticks(lambda: m.scanning is None, 10))
        self.assertEqual(t.arm.moves, moves)
        self.assertEqual(m.points[:2], self.before["points"][:2])
        self.assertEqual(m.point_poses[:2], self.before["poses"][:2])
        self.assertEqual(m._store["ucs"], self.before["saved"])
        self.assertEqual(m.fixed_rpy, self.before["fixed"])
        self.assertEqual(m.zero, [0., 10., .35])
        self.assertEqual(m.touch_seq, self.before["seq"] + 2)
        self.assertNotEqual(m.ucs, self.before["ucs"])
        for n in (2, 3):
            old = U.to_ucs(self.before["ucs"], m.points[n])
            np.testing.assert_allclose(old, [100. * (n - 2), 93., .5 if n == 2 else 0.], atol=1e-6)
        corners = [U.to_ucs(m.ucs, p) for p in m.points]
        # UCS хранит углы с четырьмя знаками, точки в тысячных долях миллиметра.
        self.assertAlmostEqual(corners[2][2], 0., delta=.001)
        np.testing.assert_allclose(m.twist.p4, corners[3], atol=1e-6)
        self.assertEqual(m.surface_method, "scan")
        self.assertEqual(m.survey.views, s.views)
        self.assertEqual(m.survey.reuse["frames"], s.views)
        self.assertEqual(self.capture.call_count, len(extra))
        for shot, pose in zip(m.survey.shots, s.poses):
            transform = surface_camera.transform_for(m.ucs, pose, camera_calibration())
            np.testing.assert_allclose(shot.R, transform[:3, :3], atol=1e-10)
            np.testing.assert_allclose(shot.t, transform[:3, 3], atol=1e-10)
        self.assertFalse(np.allclose(m.survey.shots[0].R, s.shots[0].R))
        self.assertIsNone(m.survey.grid)
        self.assertIsNone(m.survey.candidate)
        self.assertEqual((m.check, m.resume_at, m._confirm), (None, None, None))
        with self.assertRaisesRegex(RuntimeError, "карту Z"):
            m.start_check()
        with self.assertRaises(RuntimeError):
            m.command("surface_expand", rev=rev, x=0., y=10.)

    def test_enough_existing_data_no_camera_and_only_two_new_x_corners(self):
        t = self.t
        place(self.s, lambda x, y: x <= 0, wide=True)
        self.assertEqual({p["n"] for p in self.stage("touch")["targets"]}, {2, 4})
        self.touches()
        t.cmd("expand", x=10., y=0.)
        self.assertTrue(t.t.ticks(lambda: self.m.scanning is None, 10))
        self.capture.assert_not_called()
        for i in (0, 2):
            self.assertEqual(self.m.points[i], self.before["points"][i])
        self.assertEqual(self.m.zero, [10., 0., .35])

    def test_stop_after_first_touch_preserves_all_original_coordinates(self):
        t = self.t
        place(self.s, lambda x, y: y <= 0, wide=True)
        self.begin()
        self.contact()
        t.pump_guide_until_wait()
        self.m.command("stop")
        self.assertIsNone(self.m.guide)
        with self.assertRaises(RuntimeError):
            t.cmd("expand", x=0., y=10.)
        self.assertEqual(self.coordinates(), self.before)

    def test_wrong_start_and_premature_confirmation_do_not_move(self):
        t = self.t
        place(self.s, lambda x, y: y <= 0, wide=True)
        before = list(t.arm.moves)
        with self.assertRaises(RuntimeError):
            t.cmd("expand", x=0., y=10.)
        t.cmd("extend", clearance=20)
        with self.assertRaises(RuntimeError):
            t.cmd("start", owner=t.owner)
        self.assertEqual(t.arm.moves, before)
        self.assertEqual(self.coordinates(), self.before)

    def test_confirm_rejects_modified_target_and_calibration(self):
        t = self.t
        place(self.s, lambda x, y: y <= 0, wide=True)
        self.touches()
        for x, y in ((1., 10.), (0., 9.), (False, 10.)):
            with self.assertRaises(RuntimeError):
                t.cmd("expand", x=x, y=y)
        changed = camera_calibration()
        changed[0][0, 3] += .2
        with patch("rawshan.calib.to_base.calibration", return_value=changed):
            with self.assertRaises(RuntimeError):
                t.cmd("expand", x=0., y=10.)
        self.assertEqual(self.coordinates(), self.before)

    def test_camera_failure_cannot_enable_touches(self):
        t = self.t
        place(self.s, lambda x, y: y <= 0, wide=True, omit=lambda x, y: y > 90)
        self.stage("rescan")
        self.capture.side_effect = RuntimeError("Обрыв камеры")
        self.begin()
        t.pump_guide()
        self.assertTrue(self.capture.called)
        self.assertIsNone(self.s.return_pose)
        self.assertIsNone(self.s.grid)
        with self.assertRaises(RuntimeError):
            t.cmd("expand", x=0., y=10.)
        self.assertEqual(self.coordinates(), self.before)

    def test_new_view_of_background_prevents_expansion(self):
        t = self.t
        place(self.s, lambda x, y: y <= 0, wide=True, omit=lambda x, y: y > 90)

        def edge(ucs, pose, cancel):
            shot = flat_shot(ucs, pose)
            v, u = np.indices(shot.depth.shape)
            xyz = shot._project(u, v, shot.depth)
            shot.depth[xyz[..., 1] > 92] += 9.
            return shot

        self.capture.side_effect = edge
        self.begin()
        t.pump_guide()
        self.assertTrue(self.capture.called)
        self.assertFalse(self.s.quality.get("can_control"))
        for cmd, args in (("extend", dict(clearance=20)), ("expand", dict(x=0., y=10.))):
            with self.assertRaises(RuntimeError):
                t.cmd(cmd, **args)
        self.assertEqual(self.coordinates(), self.before)

    def test_unreachable_extra_frame_must_not_be_skipped(self):
        place(self.s, lambda x, y: y <= 0, wide=True, omit=lambda x, y: y > 90)
        self.stage("rescan")
        with patch.object(self.t.arm, "inverse_kin", return_value=None), self.assertRaises(RuntimeError):
            self.t.cmd("extend", clearance=20)
        self.assertIsNone(self.m.guide)
        self.capture.assert_not_called()
        self.assertEqual(self.coordinates(), self.before)

    def test_pose_changed_after_return(self):
        t = self.t
        place(self.s, lambda x, y: y <= 0, wide=True)
        t.arm.p[0] += 3.
        with self.assertRaises(RuntimeError):
            t.cmd("extend", clearance=20)
        self.assertIsNone(self.m.guide)
        self.assertEqual(self.coordinates(), self.before)

    def test_program_already_outside_ucs_survey_then_expand_both_sides(self):
        # Без готовых матриц высот. Все кадры проходят путь от имитации камеры до сшивки.
        t, m = self.t, self.m
        m.zero = [5., 10., .35]
        t.cmd("mode", mode="scan")
        self.s = s = m.survey
        self.before = deepcopy(self.coordinates())
        self.assertTrue(s.outside_ucs)
        with self.assertRaises(RuntimeError):
            m.start_check()
        t.cmd("scan")
        self.assertTrue(t.t.ticks(lambda: m.scanning is None, 3))
        self.assertEqual(s.views, 1)
        t.cmd("plan", clearance=20)
        self.assertEqual(m.guide.extension, "survey")
        with self.assertRaises(RuntimeError):
            t.cmd("start", owner=t.owner)
        t.cmd("extend_start", owner=t.owner)
        t.pump_guide()
        self.assertGreater(s.views, 1)
        if s.quality["placement"]["extension"]["status"] == "rescan":
            self.begin()
            t.pump_guide()
        self.assertEqual(s.views, self.capture.call_count)
        self.assertEqual({q["n"] for q in self.stage("touch")["targets"]}, {2, 3, 4})
        self.touches()
        t.cmd("expand", x=5., y=10.)
        self.assertTrue(t.t.ticks(lambda: m.scanning is None, 10))
        self.assertEqual(m.points[0], self.before["points"][0])
        self.assertEqual(m.zero, self.before["zero"])
        np.testing.assert_allclose(m.twist.p4, (108., 93., 0.), atol=1e-6)
        self.assertFalse(m.survey.outside_ucs)
        self.assertEqual(m.survey.views, s.views)
        self.assertEqual(m.survey.reuse["frames"], s.views)
        self.assertEqual(m.survey.reuse["added"], 0)
        self.assertEqual(m.survey.reuse["reason"], "")
        self.assertEqual(self.capture.call_count, s.views)
        self.assertIsNotNone(m.survey.candidate, m.survey.error)
        self.assertIsNone(m.survey.grid)

    def test_stop_after_final_retract_invalidates_pending_confirmation(self):
        t = self.t
        place(self.s, lambda x, y: y <= 0, wide=True)
        self.touches()
        self.m.command("stop")
        self.assertIsNone(self.s.extension_pending)
        with self.assertRaises(RuntimeError):
            t.cmd("expand", x=0., y=10.)
        self.assertEqual(self.coordinates(), self.before)

    def test_tilted_new_frame_never_replaces_original(self):
        t = self.t
        place(self.s, lambda x, y: y <= 0, wide=True)
        self.begin()
        self.contact()
        self.contact((-2., -2.))
        t.pump_guide()
        self.assertIsNone(self.s.extension_pending)
        self.assertIn("наклон", t.t.last())
        with self.assertRaises(RuntimeError):
            t.cmd("expand", x=0., y=10.)
        self.assertEqual(self.coordinates(), self.before)
