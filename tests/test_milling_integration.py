"""Both preparation and lab features in the same simulated milling job."""
import json
from pathlib import Path
import tempfile
import unittest
from zipfile import ZipFile

from experiments.milling.servo_cycle_sim import replay
from experiments.milling.trace_report import report
from test_milling_lab import STATE


class IntegratedCycle(unittest.TestCase):
    def test_supplement_adaptive_verify_then_serialize(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            program = root / "wall.nc"
            program.write_text("G21 G90\nG0 Z5\nM3\nG0 X5 Y5\nG1 Z-.3 F100\n"
                               "G1 X205 Y292 F1800\nG0 Z5\nM5\nM30\n", encoding="utf-8")
            for count in (5, 7):
                with self.subTest(count=count):
                    result = replay(program, STATE, seed_j6=5, scan=True, scene="foam_gap",
                                    adaptive=count, verify=3, stress="jitter", trace_dir=root, log=lambda _: None)
                    self.assertFalse(result["blocked"])
                    survey = result["survey"]
                    self.assertGreater(survey["initial_missing"], 0)
                    self.assertGreater(survey["extra_frames"], 0)
                    self.assertEqual(survey["missing"], 0)
                    self.assertEqual(survey["controls"], count)
                    self.assertTrue(survey["verification"]["passed"])
                    checks = survey["verification"]["points"]
                    self.assertEqual(len(checks), 3)
                    for q in checks:
                        for x, y, _ in survey["contacts"]:
                            self.assertGreater((q["x"] - x)**2 + (q["y"] - y)**2, 1)
                    trace = report(result["trace"])
                    self.assertEqual(trace["summary"]["reason"], "completed")
                    self.assertEqual(trace["summary"]["dropped"], 0)
                    self.assertEqual(trace["sent"], result["samples"])
                    with ZipFile(result["trace"]) as z:
                        scan = json.loads(z.read("mill_state.json"))["surface"]["scan"]
                        self.assertEqual(scan["control"], count)
                        self.assertEqual(scan["verification"], survey["verification"])
                        self.assertEqual(scan["quality"]["weak"], 0)
                        self.assertEqual(sum(f.endswith(".npz") for f in z.namelist()), survey["frames"])

    def test_extending_five_clears_previous_verification(self):
        import test_milling_scan as fixture
        from rawshan.processes.milling import ucs

        t = fixture.ScanTest()
        t.setUp()
        self.addCleanup(t.doCleanups)
        t.go_start()
        s = t.run_scan()
        shape = s.candidate

        def tour(action, count):
            t.cmd(action, clearance=20, count=count)
            t.cmd("start", owner=t.owner)
            self.assertIsNone(s.verification)
            self.assertIsNone(s.candidate)
            for _ in range(count):
                t.pump_guide_until_wait()
                guide = t.m.guide
                x, y = guide._contact(t.m)[0]
                t.arm.p[:3] = ucs.from_ucs(t.m.ucs, [x, y, shape(x, y)])
                guide.expected = tuple(t.arm.p)
                guide.heartbeat(t.owner)
                t.cmd("next", owner=t.owner)
            t.pump_guide()
            self.assertFalse(s.error)
            self.assertIsNotNone(s.candidate)

        tour("adaptive", 5)
        first = list(s.control)
        tour("verify", 3)
        self.assertTrue(s.verification["passed"])
        self.assertTrue(s.can_extend)
        tour("adaptive", 2)
        self.assertEqual(len(s.control), 7)
        self.assertEqual(s.control[:5], first)
        self.assertIsNone(s.verification)
        self.assertFalse(s.can_extend)
        self.assertTrue(s.quality["eligible_verify"])
        tour("verify", 3)
        self.assertTrue(s.verification["passed"])
        t.cmd("apply", reset_z=1)
        self.assertTrue(t.m.snapshot()["surface"]["ready"])
        self.assertFalse(t.m.snapshot()["surface"]["scan"]["quality"]["eligible_verify"])
