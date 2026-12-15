"""Automatic J6 winding selection is a read-only part of preflight."""
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from experiments.milling.servo_cycle_sim import replay
from rawshan.core import paths
from rawshan.processes.milling import machine, programs, wrist
from rawshan.station.sim.arm import SimArm

PROGRAM = "G21 G90\nG0 Z5\nM3\nG0 X2 Y2\nG1 Z-0.4 F600\nX50\nY30\nG0 Z5\nM5\nM30\n"
LIMITS = ((-360,)*6, (360,)*6)
POSE = (0, 0, 0, 180, 0, 0)


def analyse(j6, ik, limits=LIMITS, length=30):
    progress = {"phase": "route"}
    route = [((length, *POSE[1:]), 10, "test")]
    job = wrist.check(route, ik, POSE, (0, 0, 0, 0, 60, j6), limits,
                      None, None, 10, 5, progress)
    try:
        while True:
            next(job)
    except StopIteration as exc:
        return exc.value


class WristTest(unittest.TestCase):
    def test_interior_j6_limit_in_both_directions(self):
        for sign in (-1, 1):
            def ik(p, q):
                value = sign * (353 + min(p[0], 30-p[0]) / 5)
                return (*q[:5], value if sign*q[5] > 0 else value - sign*360)

            rep = analyse(sign*353, ik)
            self.assertEqual(rep["worst"], "bad")
            self.assertEqual(rep["j6"]["current"]["margin"], 4)
            self.assertEqual(rep["j6"]["best"]["shift"], -sign*360)
            self.assertEqual(rep["j6"]["best"]["margin"], 353)
            self.assertEqual(rep["calls"], 14)

    def test_large_program_probes_alternative_without_changing_current_report(self):
        calls = []
        def ik(p, q):
            calls.append((p[0], q[5]))
            return q
        rep = analyse(357, ik, length=40000)
        self.assertEqual(rep["calls"], len(calls))
        self.assertEqual(len([v for x, v in calls if v == 357]), 8001)
        self.assertLess(rep["calls"], 8070)
        self.assertEqual(rep["worst"], "bad")
        self.assertTrue(rep["j6"]["best"]["estimated"])
        self.assertEqual(rep["j6"]["best"]["probes"], len(calls)-8001)
        self.assertEqual(calls[-1], (40000, -3))

    def test_probe_mismatch_does_not_suggest_rotation(self):
        def ik(p, q):
            return (*q[:5], 357) if p[0] == 640 else q
        rep = analyse(357, ik, length=1000)
        self.assertNotIn("best", rep["j6"])
        self.assertEqual(rep["worst"], "bad")

    def test_no_extra_check_with_adequate_clearance(self):
        rep = analyse(30, lambda p, q: q)
        self.assertEqual(rep["calls"], 7)
        self.assertEqual(rep["j6"]["status"], "keep")
        self.assertNotIn("best", rep["j6"])

    def test_ignoring_seed_and_other_red_axes_block_suggestions(self):
        for ik in (lambda p, q: (*q[:5], 357),
                   lambda p, q: (*q[:4], 0 if p[0] else 60, q[5]),
                   lambda p, q: None if q[5] < 0 and p[0] > 5 else q):
            rep = analyse(357, ik)
            self.assertEqual(rep["worst"], "bad")
            self.assertEqual(rep["j6"]["status"], "no_fit")
            self.assertNotIn("best", rep["j6"])

    def test_normalizing_the_current_winding_must_not_pass_check(self):
        with self.assertRaisesRegex(RuntimeError, "Начальные углы"):
            analyse(-357, lambda p, q: (*q[:5], 3))

    def test_no_assumption_about_limits_or_unreachable_points(self):
        self.assertEqual(analyse(357, lambda p, q: q, None)["j6"]["status"], "unavailable")
        self.assertEqual(analyse(357, lambda p, q: None)["j6"]["status"], "unavailable")
        rep = analyse(178, lambda p, q: q, ((-180,)*6, (180,)*6))
        self.assertEqual(rep["j6"]["status"], "no_fit")

    def test_real_panel_check_never_moves_and_binds_the_result_to_winding(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(paths, "MILLING_DIR", tmp):
            arm = SimArm((50, 0, 0, 180, 0, 0))
            arm.read_joint_pose = lambda: (*arm._joints(arm.p)[:5], joint)
            arm.inverse_kin = lambda p, seed, tcp=None: (*arm._joints(p)[:5], seed[5])
            m = machine.Machine(arm, lambda *a: None, str(Path(tmp, "test.json")))
            m.on_connect()
            for n, pos in enumerate(((50,0,0), (150,0,0), (50,100,0)), 1):
                arm.p[:3] = pos
                m.ucs_point(n)
            m.tool_axis_from_points()
            m.open_program(programs.save("test.nc", PROGRAM))
            joint = -357.
            with patch.object(arm, "move_joints", side_effect=AssertionError("unexpected MoveJ")):
                m.start_check()
                while m._check_job:
                    m.tick()
                self.assertEqual(m.check["j6"]["best"]["start"], 3)
                with self.assertRaisesRegex(RuntimeError, "красные"):
                    m.run()
                joint = 3.
                m.start_check()
                while m._check_job:
                    m.tick()
                self.assertEqual(m.check["j6"]["status"], "keep")
                joint = -357.
                with self.assertRaisesRegex(RuntimeError, "оборот J6"):
                    m.run()
                self.assertIsNone(m.check)
                self.assertFalse(arm.moves or arm.queued or arm.servo_log)

    def test_replay_restarts_at_setup_and_checks_again(self):
        state = dict(points=[[670, 260, 880], [670, 160, 880], [670, 260, 960], [669, 160, 960]],
                     live=dict(flange=[0, 0, 0, 92, 0, 178]), limits=dict(rapid=80), speed_pct=100)
        with tempfile.TemporaryDirectory() as tmp:
            file = Path(tmp, "job.nc")
            file.write_text(PROGRAM, encoding="utf-8")
            result = replay(file, {"machine": state}, -355, log=lambda text: None, auto_j6=True)
            self.assertGreater(result["original"]["calls"], result["calls"])
            self.assertEqual(result["original"]["worst"], "bad")
            self.assertEqual(result["original"]["j6"]["best"]["shift"], 360)
            self.assertEqual(result["worst"], "ok")
            self.assertFalse(result["blocked"])
            self.assertEqual(result["final"], [50, 30, 5])
