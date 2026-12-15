"""Model-only replay, jerk windows and variant selection. No hardware."""
import base64
import copy
import hashlib
import unittest

import numpy as np

from rawshan.processes.milling import programs, servo, trajectory_review as review


class MotionReview(unittest.TestCase):
    def test_strict_budget_and_no_metric_regression(self):
        ref = dict(seconds=100., jerk=1000., turns=500., plunges=100.,
                   peak_mm=[1., 2., 3.], rms_mm=[.5, 1., 2.])
        better = dict(ref, seconds=103., jerk=200.)
        self.assertLess(review.rank(better, ref), 1)
        self.assertEqual(review.rank(ref, ref), 1)
        for change in (dict(seconds=103.001), dict(turns=500.1), dict(plunges=101),
                       dict(peak_mm=[.5, 2.01, 2.]), dict(rms_mm=[.5, 1., 2.01])):
            self.assertIsNone(review.rank({**better, **change}, ref))

    def test_no_differentiation_across_stops_and_dwell_alignment(self):
        stages = [dict(poses=np.full((n, 6), x), cmd=np.zeros(n, dtype=int), seconds=duration)
                  for n, x, duration in [(4, 0., .03), (5, 0., .05), (7, 1000., .06)]]
        cmds = [dict(kind="L", line=4, speed=1, to=[0]*6)]
        metrics = review.score(stages, .01, {}, 1000, False)
        data = review.describe(stages, cmds, [0]*6, .01, metrics)
        self.assertEqual(metrics["jerk"], 0)
        self.assertEqual(base64.b64decode(data["heat"]), bytes(15))
        self.assertFalse(any(data["events"].values()))

    def test_viewer_does_not_change_default_trajectory(self):
        text = "G21 G90\nG0 Z6\nG0 X15 Y5\nG1 Z-0.3 F120\nG1 X80 F1100\nG4 P0.1\nG1 Y60\nG0 Z5"
        state = dict(mode="servo", limits=dict(acc=1600.))
        args = ("part.nc", text, hashlib.sha256(text.encode()).hexdigest(), state)
        for dt in (10, 20):
            plain = programs.material_program(*args, period_ms=dt)["playback"]
            self.assertNotIn("review", plain)
            plan = programs.material_program(*args, period_ms=dt, review=True)["playback"]
            self.assertEqual(plain["data"], plan["data"])
            report = plan["review"]
            self.assertGreater(len(report["rows"]), 1)
            for part in (plan, report.get("alternative", plan)):
                self.assertEqual(len(base64.b64decode(part["heat"])), part["count"])
                self.assertTrue(part["events"]["jerk"])
                for events in part["events"].values():
                    self.assertTrue(all(0 <= e["tick"] < part["count"] for e in events))
            self.assertEqual(state["limits"]["acc"], 1600.)

    def test_retiming_preserves_commands_endpoints_pauses_and_feed(self):
        start = [0.]*6
        corners = [(100,0), (100,100), (160,130), (130,100), (160,0)]*3
        cmds = [dict(kind="L", line=k+1, speed=45., to=[x,y,0.,0.,0.,0.])
                for k, (x,y) in enumerate(corners)]
        previous = copy.deepcopy(cmds)
        base = servo.chunks(cmds, {7}, start, 1600.)
        best, report = review.choose(cmds, {7}, start, 1600., 100., .01, base)
        self.assertEqual(cmds, previous)
        self.assertTrue(report["best"])
        self.assertEqual(len(best), len(base))
        self.assertLessEqual(sum(c["seconds"] for c in best), sum(c["seconds"] for c in base)*1.03)
        for orig, ch in zip(base, best):
            self.assertEqual(ch["pause_k"], orig["pause_k"])
            np.testing.assert_array_equal(ch["poses"][[0,-1]], orig["poses"][[0,-1]])
            self.assertLessEqual(np.linalg.norm(np.diff(ch["poses"], axis=0), axis=1).max(), .450001)

    def test_straight_line_can_keep_source_and_zero_lift_is_unchanged(self):
        cmds = [dict(kind="L", line=1, speed=10., to=[10.,0.,0.,0.,0.,0.])]
        base = servo.chunks(cmds, {}, [0.]*6, 1600.)
        best, report = review.choose(cmds, {}, [0.]*6, 1600., 100., .01, base)
        self.assertIs(best, base)
        self.assertEqual(report["best"], 0)
