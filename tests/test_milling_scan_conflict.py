"""Проверка спорных узлов в полосе реза без камеры, исходных сканов и контроллера."""
import json
import os
import unittest
from unittest.mock import patch

import numpy as np

import test_milling_scan as fixture
from test_milling_rescan import survey
from rawshan.processes.milling import scan_map as SM, surface_camera


class ReportTest(unittest.TestCase):
    """Строгий режим: любой спорный узел блокирует карту (механика пересъёмки). Допуск одиночных узлов --
    test_milling_scan_flat.py."""

    @classmethod
    def setUpClass(cls):
        cls._strict = patch.multiple(SM, CONFLICT_SHARE=0.0, ROBUST_SPREAD=False)
        cls._strict.start()

    @classmethod
    def tearDownClass(cls):
        cls._strict.stop()

    def test_conflict_and_holes_reported_before_touches(self):
        s = survey()
        a, b = map(s._crop, s.H)
        a[0, 1] = .7
        b[0, 2] = .9
        a[0, 3] = b[0, 3] = np.nan
        s.solve()
        q = s.snapshot()["scan"]["quality"]
        self.assertEqual((q["weak"], q["conflict"]), (1, 2))
        self.assertEqual(q["consistent"], q["path_nodes"] - 3)
        self.assertLess(q["consistent_coverage"], q["coverage"])
        self.assertEqual(q["hole_zones"][0]["x"], s.x[3])
        report = q["stitch"]
        self.assertEqual(report["participants"], [0, 1])
        self.assertEqual(report["pairs"], [dict(frames=[0, 1], nodes=2, peak_mm=.9)])
        self.assertEqual(report["worst"], dict(x=s.x[2], y=s.y[0], frames=[0, 1], heights_mm=[0., .9]))
        self.assertEqual(report["limit_mm"], .5)
        self.assertFalse(q["can_control"] or q["can_rescan"])
        self.assertIsNone(s.candidate)
        json.dumps(s.snapshot(), allow_nan=False)

    def test_disputed_missing_node_is_not_subtracted_twice(self):
        s = survey()
        s._crop(s.H[0])[0, 3] = 8.   # медиана 4 мм, узел отбрасывается despeckle
        s.solve()
        q = s.quality
        self.assertEqual((q["weak"], q["conflict"]), (1, 1))
        self.assertEqual(q["consistent"], q["path_nodes"] - 1)
        self.assertIsNone(s.candidate)

    def test_peak_uses_stitched_values_and_unrounded_limit(self):
        s = survey()
        s.H[1] += 1.
        s._crop(s.H[1])[0, 1] += .50001
        s.solve()
        report = s.quality["stitch"]
        self.assertAlmostEqual(report["peak_mm"], .50001)
        self.assertEqual(report["offsets_mm"], [0., -1.])
        self.assertIsNone(s.candidate)


def bad_first_frame():
    sample = SM.sample_heights
    first = True

    def read(*args):
        nonlocal first
        h = sample(*args)
        if first:
            # Не зависеть от ширины полей кадра. Сбой в прежнем узле X15 Y0.
            h[np.argmin(abs(args[2])), np.argmin(abs(args[1] - 15))] += .91
            first = False
        return h
    return patch.object(SM, "sample_heights", side_effect=read)


class RetakeTest(unittest.TestCase):
    """Строгий режим: любой спорный узел блокирует карту (механика пересъёмки). Допуск одиночных узлов --
    test_milling_scan_flat.py."""

    @classmethod
    def setUpClass(cls):
        cls._strict = patch.multiple(SM, CONFLICT_SHARE=0.0, ROBUST_SPREAD=False)
        cls._strict.start()

    @classmethod
    def tearDownClass(cls):
        cls._strict.stop()

    def setUp(self):
        self.t = t = fixture.ScanTest()
        t.setUp()
        self.addCleanup(t.doCleanups)
        with bad_first_frame():
            self.home = t.auto_scan(t.capture(0))
        self.s = s = t.m.survey
        self.original = s.views
        self.peers = [i for i, h in enumerate(s.H) if np.isfinite(s._crop(h)[0, 3])]
        self.assertGreater(len(self.peers), 2)
        self.assertEqual(s.quality["stitch"]["participants"], self.peers)
        self.assertTrue(s.quality["can_rescan"], s.error)
        self.assertFalse(s.can_control)
        self.assertIsNone(s.candidate)

    def run_retake(self, capture):
        t = self.t
        moves = len(t.arm.moves)
        t.cmd("rescan", clearance=20)
        self.assertEqual(len(t.arm.moves), moves)
        self.assertEqual(sum(kind == "frame" for kind, _ in t.m.guide.stops), len(self.peers))
        with patch.object(surface_camera, "capture", side_effect=capture):
            t.cmd("start", owner=t.owner)
            t.pump_guide()
        np.testing.assert_allclose(t.arm.p, self.home)

    def test_all_observers_repeated_and_original_records_retained(self):
        s = self.s
        before = [h.copy() for h in s.H]
        self.run_retake(self.t.capture(0))
        self.assertFalse(s.error)
        self.assertIsNotNone(s.candidate)
        self.assertIsNone(s.grid)
        self.assertEqual(s.quality["consistent_coverage"], 100.)
        self.assertEqual(s.quality["retake"]["original"], self.peers)
        self.assertEqual(s.quality["retake"]["replacement"], list(range(self.original, s.views)))
        self.assertEqual(s.quality["scan_id"], os.path.basename(s.folder))
        for i in self.peers:
            np.testing.assert_array_equal(s.H[i], before[i])
            self.assertIsNone(s.quality["stitch"]["offsets_mm"][i])
        s.solve()
        self.assertTrue(s.can_control, s.error)
        json.dumps(s.snapshot(), allow_nan=False)

    def test_repeat_disagrees_no_second_attempt(self):
        with bad_first_frame():
            self.run_retake(self.t.capture(0))
        self.assertIsNone(self.s.candidate)
        self.assertEqual(self.s.quality["conflict"], 1)
        self.assertFalse(self.s.quality["can_rescan"] or self.s.can_control)

    def test_missing_repeat_cannot_remove_conflict(self):
        def blocked(*args):
            return fixture.FakeShot(0, 0, blocked="нет глубины")
        self.run_retake(blocked)
        self.s.solve()
        self.assertIn("не измерил", self.s.error)
        self.assertIsNone(self.s.candidate)
        self.assertFalse(self.s._retaken)
        self.assertFalse(self.s.quality["can_rescan"] or self.s.can_control)

    def test_one_unreachable_pose_blocks_entire_retake(self):
        ik = self.t.arm.inverse_kin
        answers = iter([None] + [True] * len(self.peers))

        def skip_first(*args):
            return ik(*args) if next(answers) else None
        with patch.object(self.t.arm, "inverse_kin", side_effect=skip_first):
            with self.assertRaisesRegex(RuntimeError, "все спорные"):
                self.t.cmd("rescan", clearance=20)
        self.assertIsNone(self.t.m.guide)
        self.assertIsNone(self.s.candidate)

    def test_repeat_pose_must_match_each_original(self):
        s = self.s
        for i in self.peers:
            s.poses.append(s.poses[i].copy())
            s.H.append(s.H[i].copy())
            s.shots.append(s.shots[i])
        s.poses[-1][0] += .21
        with self.assertRaisesRegex(RuntimeError, "поза кадра"):
            s._replace_views(self.original, self.peers, s.conflicts, .91)
        self.assertFalse(s._retaken)
        self.assertIsNone(s.candidate)

    def test_cancel_during_retake_does_not_apply_partial_group(self):
        t = self.t
        t.cmd("rescan", clearance=20)
        t.cmd("start", owner=t.owner)
        t.m.stop()
        self.s.solve()
        self.assertFalse(self.s.quality["can_rescan"] or self.s.can_control or self.s._retaken)
        self.assertIsNone(self.s.candidate)

    def test_wide_conflict_cannot_be_truncated_to_eight_views(self):
        s = self.s
        s._crop(s.H[0])[1, 10] += .9
        s.solve()
        self.assertGreater(len(s.quality["stitch"]["participants"]), SM.EXTRA_MAX)
        self.assertFalse(s.quality["can_rescan"] or s.can_control)
        self.assertIsNone(s.candidate)
        self.assertFalse(s.quality["extra"])
