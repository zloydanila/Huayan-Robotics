"""Ferret: poses, paired calibration, tool reference and scan rejection. No hardware."""
from contextlib import ExitStack, redirect_stdout
import io
import json
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from experiments.milling import ferret_tip as FT
from rawshan.calib import collect as CL, color_depth as CD, to_base
from rawshan.processes.milling import scan_map as SM, scan_quality as Q, ucs as U
import test_handeye_collect as synthetic
from test_milling_rescan import survey


class Calibration(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.root = Path(stack.enter_context(tempfile.TemporaryDirectory()))
        self.he, self.cd = self.root / 'hand_eye.json', self.root / 'color_depth.json'
        self.tip = self.root / 'tip.json'
        for mod, key, value in [(CL, "RESULT_FILE", self.he), (CD, "RESULT_FILE", self.cd),
                                (SM, "TIP_FILE", self.tip), (FT, "HANDEYE_RUNS_DIR", self.root),
                                (to_base, "calib_file", lambda name: self.root / name)]:
            stack.enter_context(patch.object(mod, key, value))
        stack.enter_context(redirect_stdout(io.StringIO()))
        self.run = synthetic.SolveRun().run_dict()
        self.x, self.res, self.ids = CL.solve_run(self.run)
        self.depth = dict(mean_mm=.3, max_mm=.7, mean_deg=.15, max_deg=.28, n_used=15)
        CL.S.save(self.he, np.eye(4), self.res, 15)
        CD.save(np.eye(4), self.depth, path=self.cd)
        self.tip.write_text('{"tip_flange":[1,2,3]}')
        self.original = self.he.read_bytes(), self.cd.read_bytes()

    def save(self):
        CL.save_pair(self.root, self.x, self.res, 15, np.eye(4), self.depth)

    def test_pair_new_id_invalidates_old_tip_and_mixed_files(self):
        np.testing.assert_equal(SM.tip_flange(), [1, 2, 3])
        self.save()
        pair, key = to_base.camera_pair()
        self.assertTrue(key)
        np.testing.assert_allclose(pair[0], self.x)
        self.assertEqual(next(self.root.glob("before_*/hand_eye.json")).read_bytes(), self.original[0])
        self.assertIsNone(SM.tip_flange())
        FT.save_tip(dict(tip_flange=[2, 3, 4], pair_id=key))
        np.testing.assert_equal(SM.tip_flange(), [2, 3, 4])
        self.assertTrue(list(self.root.glob("before_tip_*/tip.json")))
        self.cd.write_bytes(self.original[1])
        with self.assertRaisesRegex(RuntimeError, "Разные серии"):
            to_base.calibration()

    def test_io_failure_restores_first_file(self):
        real = os.replace

        def replace(src, dst):
            if dst == self.cd:
                raise OSError("disk full")
            return real(src, dst)

        with patch.object(CL.os, "replace", side_effect=replace), self.assertRaises(OSError):
            self.save()
        self.assertEqual(self.original, (self.he.read_bytes(), self.cd.read_bytes()))

    def test_check_only_and_solver_failures_leave_pair_untouched(self):
        with patch.object(CL, 'load_run', return_value=self.run), patch.object(CD, 'solve_run') as solve:
            solve.return_value = np.eye(4), self.depth
            CL.solve_and_save(self.root, check_only=True)
            solve.side_effect = ValueError('no depth')
            with self.assertRaisesRegex(SystemExit, 'no depth'):
                CL.solve_and_save(self.root, drop=[2])
            solve.assert_called_with(self.root, drop=[2])
            solve.side_effect = None
            solve.return_value = np.eye(4), dict(self.depth, mean_deg=.31)
            with self.assertRaisesRegex(SystemExit, 'разброс'):
                CL.solve_and_save(self.root)
            solve.return_value = np.eye(4), self.depth
            with patch.object(CL, "tilt_coverage", return_value=dict(L=1, R=3, U=4, D=4)):
                with self.assertRaisesRegex(SystemExit, "наклонов"):
                    CL.solve_and_save(self.root)
        self.assertEqual(self.original, (self.he.read_bytes(), self.cd.read_bytes()))
        self.assertFalse(list(self.root.glob('before_*')))

    def test_excluded_depth_not_used(self):
        (self.root / 'poses.json').write_text(json.dumps(dict(self.run, depth_intrinsics={'fx': 1})))
        for k in range(1, 5):
            np.save(self.root / f'pose_{k:02}_depth.npy', np.full((3, 3), k))
        with patch("rawshan.hw.camera.depth_pattern.apply_pattern", side_effect=lambda v: v), \
                patch.object(CD, "solve_from_images") as solve:
            CD.solve_run(self.root, drop=[2])
        self.assertEqual([d[0, 0] for d in solve.call_args.args[1]], [1, 3, 4])
        with self.assertRaises(ValueError):
            CL.solve_run(self.run, drop=[0])

    def test_bad_controller_input_is_rejected(self):
        cps = Mock()
        for values in ([], [0.]*5, [0.]*5 + [np.nan]):
            cps.HRIF_ReadActJointPos.side_effect = lambda b, r, out: out.extend(values) or 0
            with self.assertRaisesRegex(RuntimeError, 'HRIF_ReadActJointPos'):
                CL.read_flange(cps)
        cps.HRIF_RPY2Quaternion.side_effect = lambda *args: args[-1].extend([0.]*4) or 0
        with self.assertRaisesRegex(RuntimeError, 'кватернион'):
            CL.check_rpy_convention(cps)

    def test_depth_timeout_and_pose_drift(self):
        camera = Mock()
        camera.read.return_value = None
        with patch.object(CL.time, "monotonic", side_effect=[0., 1., 11.]):
            with self.assertRaisesRegex(RuntimeError, "1/10"):
                CL.average_depth(camera, np.ones((5, 5)))
        before = [0.] * 6
        with patch.object(CL, "read_flange_still", side_effect=[(before, []), ([.08]+before[1:], [])]), \
                patch.object(FT.surface_camera, "capture") as capture:
            with self.assertRaisesRegex(RuntimeError, "сместилась"):
                FT.observe(None, before, before[3:])
            capture.assert_called_once()

    def test_tip_command_reads_only_and_requires_confirmation(self):
        points = [[0, 0, 0], [60, 0, 0], [0, 50, 0]]
        item = dict(pose=[0.]*6, fixed_rpy=[0.]*3, points=points,
                    point_poses=[p + [0.]*3 for p in points])
        config = self.root / "milling.json"
        config.write_text(json.dumps(dict(ucs=dict(ferret=item))))
        self.save()
        cps = Mock(spec=["HRIF_Connect", "HRIF_DisConnect", "HRIF_ReadActJointPos", "HRIF_GetForwardKin"])
        cps.HRIF_Connect.return_value = 0
        cps.HRIF_ReadActJointPos.side_effect = lambda b, r, out: out.extend([0.]*6) or 0
        cps.HRIF_GetForwardKin.side_effect = lambda *args: args[-1].extend([0., 0., 150., 0., 0., 0.]) or 0
        marks = {i+1: (0, i, 0) for i in range(3)}
        shot = SimpleNamespace(blocked="", point=lambda i, j: np.add(points[i], [10., 20., 100.]))
        sdk = SimpleNamespace(CPSClient=lambda: cps)
        with patch.dict("sys.modules", CPS=sdk), patch("sys.argv", ["tool", "--ucs", "ferret"]), \
                patch.object(FT, "calib_file", return_value=config), patch.object(CL.time, 'sleep'), \
                patch.object(FT.surface_camera, 'capture', return_value=shot), \
                patch.object(SM, "corrected_depth", return_value=None), \
                patch("experiments.milling.surface_scan_try.pick_marks", return_value=marks), \
                patch("builtins.input", side_effect=["нет", "ДА"]):
            FT.main()
            self.assertIsNone(SM.tip_flange())
            FT.main()
        self.assertEqual(cps.HRIF_DisConnect.call_count, 2)
        np.testing.assert_allclose(SM.tip_flange(), [10., 20., 100.])

    def test_three_marks_at_rotated_pose_and_inconsistent_click(self):
        ucs, rpy = [0, 0, 0, 13, -6, 71], [175, 23, -41]
        corners = np.array([[0, 0, 0], [60, 0, 0], [0, 50, 0]])
        marks = {i+1: (0, i, 0) for i in range(3)}
        expected = np.array([2, 3, 145])
        points = corners + U.rot(*ucs[3:]).T @ U.rot(*rpy) @ expected
        shot = SimpleNamespace(point=lambda x, y: points[x])
        tip, spread = FT.measure(shot, marks, ucs, rpy, corners)
        np.testing.assert_allclose(tip, expected)
        self.assertLess(spread, 1e-8)
        points[-1, 2] += .51
        with self.assertRaisesRegex(ValueError, r'расходятся.*3: X [-+]0\.00 Y [-+]0\.00 Z \+0\.34'):
            FT.measure(shot, marks, ucs, rpy, corners)
        tip, spread = FT.measure(shot, marks, ucs, rpy, corners, tol=1.)   # --tol 1
        self.assertAlmostEqual(spread, .51)
        np.testing.assert_allclose(tip, expected, atol=.2)
        del marks[3]
        with self.assertRaises(ValueError):
            FT.measure(shot, marks, ucs, rpy, corners)


class Stitch(unittest.TestCase):
    def test_global_shift_report_does_not_correct_or_release_scan(self):
        s = survey()
        xy = [(i*50, j*70) for i in range(3) for j in range(3)]
        s.H = [np.full_like(s.H[0], .01885*x - .04326*y) for x, y in xy]
        s.poses = [[x, y, 150., 0., 0., 0.] for x, y in xy]
        s.solve()
        st = s.quality["stitch"]
        self.assertTrue(st["shift_blocked"])
        self.assertEqual(st["max_shift_frame"], 2)
        self.assertAlmostEqual(st["max_shift_mm"], 6.0564)
        self.assertAlmostEqual(st["trend"]["angle_deg"], 2.70, places=2)
        self.assertTrue(st["trend"]["systematic"])
        self.assertFalse(s.can_control)
        self.assertIsNone(s.candidate)
        s.poses[0][3] = 1.
        s.solve()
        self.assertIsNone(s.quality["stitch"]["trend"])

    def test_trend_needs_two_axes_and_a_consistent_signal(self):
        self.assertIsNone(Q.shift_trend([[i, 0] for i in range(6)], range(6), .5))
        xy = [[i*50, j*70] for i in range(3) for j in range(3)]
        self.assertIsNone(Q.shift_trend(xy[:4], [0]*4, .5))
        self.assertFalse(Q.shift_trend(xy, [0]*8 + [5], .5)["systematic"])

    def test_even_one_large_disagreement_under_cut_blocks(self):
        s = survey()
        self.assertTrue(s.cut_support[0, 12])
        s._crop(s.H[0])[0, 12] = 1.2
        s.solve()
        self.assertFalse(s.can_control)
        self.assertIsNone(s.candidate)
        self.assertEqual(s.quality["conflict"], 1)


if __name__ == "__main__":
    unittest.main()
