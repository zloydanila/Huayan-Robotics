"""Offline-only checks for the recorder, parameter search and simulated failures."""
import json
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import patch
import zipfile

import numpy as np

from apps.mill.service import MillService
from experiments.milling.servo_cycle_sim import replay
from experiments.milling.trace_report import report
from rawshan.processes.milling import servo, tuning
from rawshan.hw.arm.elfin_arm import ElfinArm

STATE = json.loads((Path(__file__).resolve().parents[1] / "experiments" / "milling" / "wall_sim.json")
                   .read_text(encoding="utf-8"))


class Lab(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.file = self.root / "wall.nc"
        self.file.write_text("G21 G90\nG0 Z5\nM3\nG0 X5 Y5\nG1 Z-.3 F100\n"
                             "G1 X205 Y292 F1800\nG0 Z5\nM5\nM30\n", encoding="utf-8")

    def run_wall(self, **kw):
        return replay(self.file, STATE, seed_j6=5, trace_dir=self.root, log=lambda _: None, **kw)

    def test_jitter_trace_includes_all_packets_and_scan(self):
        result = self.run_wall(scan=True, adaptive=5, stress="jitter", profile="balanced")
        stats = report(result["trace"])
        self.assertEqual(stats["sent"], result["samples"])
        self.assertEqual(stats["events"]["push"], result["packets"])
        self.assertGreater(stats["aligned"], 0)
        self.assertIs(stats["summary"]["servo_fast"], False)
        self.assertEqual(stats["summary"]["dropped"], 0)
        self.assertEqual(stats["summary"]["reason"], "completed")
        self.assertAlmostEqual(result["chosen"]["seconds"], result["plan_s"])
        with zipfile.ZipFile(result["trace"]) as z:
            self.assertIsNone(z.testzip())
            self.assertEqual(z.read("program.nc"), self.file.read_bytes())
            self.assertEqual(len([s for s in z.namelist() if s.endswith(".npz")]), result["survey"]["frames"])
            self.assertEqual(json.loads(z.read("mill_state.json"))["surface"]["scan"]["control"], 5)

    def test_fast_trace_tracks_active_buffer_and_schedule(self):
        result = self.run_wall(stress="jitter", servo_fast=True, lift=10)
        stats = report(result["trace"])
        self.assertIs(stats["summary"]["servo_fast"], True)
        self.assertEqual(stats["summary"]["period_s"], .01)
        self.assertEqual(stats["summary"]["reason"], "completed")
        self.assertEqual(stats["summary"]["min_buffer_points"], stats["min_buffer_samples"])
        self.assertEqual(result["min_buffer_points"], stats["min_buffer_samples"])
        self.assertGreater(result["min_buffer_points"], 0)
        with self.assertRaisesRegex(ValueError, "10 мс"):
            self.run_wall(servo_fast=True, period_ms=20)

    def test_archive_api_requires_completed_current_job(self):
        from fastapi.testclient import TestClient
        from types import SimpleNamespace
        from apps.mill.server import create_app
        trace = SimpleNamespace(ready=False, id="run1", path=self.root / "run1.zip")
        trace.path.write_bytes(b"sample")
        svc = SimpleNamespace(machine=SimpleNamespace(trace=trace))
        with TestClient(create_app(service=svc, pendant=False)) as client:
            uri = "/mill/api/trace/run1.zip"
            self.assertEqual(client.get(uri).status_code, 404)
            trace.ready = True
            self.assertEqual(client.get(uri).content, b"sample")
            self.assertEqual(client.get("/mill/api/trace/other.zip").status_code, 404)
            self.assertEqual(client.post("/mill/api/cmd/tune", json={"period_ms": 8}).status_code, 400)
            self.assertEqual(client.post("/mill/api/cmd/surface_adaptive", json={"count": 7}).status_code, 400)

    def test_scan_rejects_missing_coverage_and_calibration_drift(self):
        for scene, why in [("hole", "без опоры"), ("bad_calibration", "расходятся по Z")]:
            with self.subTest(scene=scene), self.assertRaisesRegex(RuntimeError, why):
                self.run_wall(scan=True, adaptive=5, scene=scene, survey_only=True)
        self.assertFalse(list(self.root.glob("*.zip")))

    def test_seven_distinct_adaptive_contacts(self):
        result = self.run_wall(scan=True, adaptive=7, scene="foam", survey_only=True)
        survey = result["survey"]
        self.assertEqual(len(set(tuple(pt[:2]) for pt in survey["contacts"])), 7)
        self.assertEqual(survey["coverage"], 100)
        self.assertLess(survey["max_z_error"], .3)
        self.assertFalse(list(self.root.glob("*.zip")))

    def test_underflow_and_slow_solver(self):
        for stress, stride in (("stall", servo.IK_EVERY), ("stall", 1), ("slow_ik", 1)):
            with self.subTest(stress=stress, stride=stride), patch.object(servo, "IK_EVERY", stride):
                result = self.run_wall(stress=stress)
                self.assertTrue(result["blocked"])
                stats = report(result["trace"])
                self.assertNotEqual(stats["summary"]["reason"], "completed")
                self.assertEqual(stats["sent"], result["samples"])
                if stress == "slow_ik":
                    self.assertEqual(result["samples"], 0)
                    self.assertIn("слишком медленный", result["failure"]["reason"])

    def test_sampled_ik_sustains_the_same_slow_controller(self):
        # Same deterministic 13–17 ms latency as the controller-only failure case above.
        result = self.run_wall(stress="slow_ik")
        self.assertFalse(result["blocked"])
        self.assertGreater(result["transport"]["ik_calls"], 0)
        self.assertLess(result["transport"]["ik_calls"], result["samples"])
        self.assertGreater(result["min_buffer_points"], 0)
        stats = report(result["trace"])
        self.assertEqual(stats["summary"]["reason"], "completed")
        self.assertEqual(stats["sent"], result["samples"])

    def test_transfer_model_resets_at_pauses_and_scales_linearly(self):
        v = np.ones((100, 3))
        p, e = tuning.response(v, .01, 14)
        double = tuning.response(2*v, .01, 14)
        np.testing.assert_allclose(double, [2*p, 4*e])
        self.assertGreater(p, 0)
        result = tuning.evaluate([dict(poses=k*v, seconds=1.) for k in (0, 500)], .01)
        self.assertEqual(result["peak_mm"], [0., 0., 0.])

    def test_budgets_are_hard_limits(self):
        commands = [dict(kind="L", to=(*pt, 0, 0, 0), speed=50.)
                    for pt in ((100, 0, 0), (100, 100, 0), (100, 100, -1))]
        for dt in (10, 20):
            r = tuning.sweep(commands, {}, (0.,)*6, 2500, 80, dt)
            base = r["rows"][0]
            for k, budget in tuning.BUDGETS.items():
                choice = r["rows"][r["best"][k]]
                self.assertLessEqual(choice["seconds"], base["seconds"]*(1+budget))
                self.assertLessEqual(choice["pct"], 80)
                self.assertLessEqual(choice["acc"], 2500)
                self.assertLessEqual(choice["jerk"], base["jerk"])
        self.assertIsNone(tuning.sweep(commands, {}, (0.,)*6, 2500, 80, cancel=lambda: True))

    def test_single_cps_request_for_joints_and_tcp(self):
        arm = object.__new__(ElfinArm)
        arm.rbt_id = arm.box_id = 0
        from unittest.mock import Mock
        arm.cps = Mock()
        arm.cps.HRIF_ReadActPos.side_effect = lambda b, r, out: out.extend(range(24)) or 0
        self.assertEqual(arm.read_pose_with_joints(), (tuple(range(6,12)), tuple(range(6))))
        self.assertEqual(len(arm.cps.method_calls), 1)

    def test_trial_rejects_stale_check_and_pose(self):
        from unittest.mock import Mock
        svc = object.__new__(MillService)
        svc._stopping = threading.Event()
        svc.status, svc._generation, svc._tune = "ready", 0, None
        svc._jog_until = svc._orient_fix = False
        m = svc.machine = Mock()
        m._store, m.pose, m._speed_pct = {"mode":"servo"}, (0.,)*6, 100
        m.job = m.guide = m.scanning = m._check_job = None
        m.tuning_input.return_value = ("program", "hash")
        m._parse.return_value = (None, "hash")
        with patch.object(tuning, "recommend", return_value=dict(period_ms=10, best={"balanced":0},
                                                               rows=[dict(acc=500, pct=90)])):
            svc._parameters("tune", 10)
            svc._tune["thread"].join(1)
            token = svc._current_trial()["token"]
            with self.assertRaises(RuntimeError):
                svc._parameters("use_tuning", 20, "balanced", token)
            m.pose = (3.,)*6
            with self.assertRaises(RuntimeError):
                svc._parameters("use_tuning", 10, "balanced", token)
            m.set_limits.assert_not_called()
            svc._parameters("tune", 10)
            svc._tune["thread"].join(1)
            svc._parameters("use_tuning", 10, "balanced", svc._current_trial()["token"])
            m.set_limits.assert_called_once_with(acc=500)
            m._changed.assert_called_once()
            m.set_speed.assert_not_called()
            m.run.assert_not_called()
