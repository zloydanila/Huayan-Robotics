"""Replay the 17 December A4 timing failure without hardware, files from the workshop or wall-clock sleeps."""
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from experiments.milling.servo_cycle_sim import Clock, M, P, ReplayArm, kin, paths, sim
from rawshan.hw.arm import elfin_arm
from rawshan.processes.milling import servo


class ServoLatency(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.clock = Clock()
        self.enterContext(patch.object(paths, "MILLING_DIR", tmp.name))
        for module in (sim, M, elfin_arm):
            self.enterContext(patch.object(module, "time", self.clock))

        self.arm = ReplayArm((600., 0, 300., 180., 0., 0.), 2000.)
        self.messages = []
        self.m = M.Machine(self.arm, lambda text, *a: self.messages.append(text),
                           str(Path(tmp.name) / "settings.json"))
        self.m.on_connect()
        self.m._store["limits"].update(rapid=300., acc=2500.)
        P.save("job.nc", "G21 G90\nG0 Z5\nM3\nG0 X2 Y2\nG1 Z-0.4 F100\nG1 X50 F420\nY30\nG0 Z5\nM5\nM30\n")
        self.m.open_program("job.nc")
        for i, p in enumerate(((790, 0, 148), (890, 0, 148), (790, 80, 148), (890, 80, 148)), 1):
            self.arm.p[:3] = p
            self.m.ucs_point(i)
        self.m.tool_axis_from_points()
        self.arm.p[:3] = (600., 0, 300.)
        self.arm.use_kinematics(kin)
        self.arm.recorded = []
        self.m.set_mode("servo")
        self.m.set_speed(100)
        self.m.start_check()
        for _ in range(100):
            self.clock.sleep(.005)
            self.m.tick()
            if not self.m._check_job:
                break
        self.assertEqual(self.m.check["worst"], "ok")

    def play(self, period_ms):
        m, arm = self.m, self.arm
        m.run(period_ms=period_ms)
        if m._confirm:
            m.run(period_ms=period_ms)
        sv = m.job["servo"]
        counts = [len(c["poses"]) for c in sv["chunks"]]
        self.assertEqual(len(counts), 3)
        # подход -- с ускорением APPROACH_ACC (2026-12-18), не 2500: участки длиннее, но всё ещё короткие
        self.assertTrue(all(25 <= n < 200 for n in counts[:2]), counts[:3])
        self.assertGreater(counts[2], 1000)
        self.assertEqual(sv["dt"], period_ms / 1000)
        if period_ms == 40:
            baseline = servo.chunks(m.job["cmds"], m.job["pauses"], m.job["start_pose"], m.job["acc"])
            for normal, slow in zip(baseline, sv["chunks"], strict=True):
                np.testing.assert_array_equal(normal["poses"], slow["poses"])
                self.assertAlmostEqual(slow["seconds"], 4 * normal["seconds"])

        # Measured Push RPC ~62–78 ms. Model the other costs to reproduce
        # 101 solved at 45.8/s on the long chunk with the old 10 ms code.
        original_ik = arm.inverse_kin
        original_rpc = arm.transport.sendAndRecv

        def ik(*args):
            self.clock.sleep(.0149)
            return original_ik(*args)

        def rpc(command, result):
            self.clock.sleep(.063 if command.startswith("PushServoEsJ,") else .013)
            return original_rpc(command, result)

        arm.inverse_kin = ik
        arm.transport.sendAndRecv = rpc
        self.prompts = []
        for _ in range(5000):
            self.clock.sleep(.012 + (.005 if m.calculation_pending else .05))
            m.tick()  # actual Machine._servo_tick, including buffer counter checks
            if not m.job:
                return counts
            if m.job["paused"]:
                self.prompts.append(m.job["prompt"])
                m.command("resume")
        self.fail(f"ServoEsJ timed out in simulation: {self.messages[-2:]}")

    def assert_rejected_before_approach(self, period_ms):
        self.play(period_ms)
        self.assertFalse(self.arm.starts)
        self.assertFalse(self.arm.packets)
        self.assertFalse(self.prompts)
        error = self.m.last_servo_error
        self.assertEqual(error["chunk"], 1)
        self.assertEqual(error["accepted"], 0)
        self.assertLess(error["ik_per_s"], 1000 / period_ms)
        self.assertIn("40 мс", error["reason"])
        self.assertNotIn("20 мс", error["reason"])

    def test_10_ms_stops_before_short_approach(self):
        # Контроллер в каждой точке (как до 2026-12-18): 10 мс не успевает.
        with patch.object(servo, "IK_EVERY", 1):
            self.assert_rejected_before_approach(10)

    def test_20_ms_still_too_fast(self):
        with patch.object(servo, "IK_EVERY", 1):
            self.assert_rejected_before_approach(20)

    def test_10_ms_keeps_up_with_sampled_controller_ik(self):
        """2026-12-18: модель E10-L в каждой точке, контроллер -- раз в IK_EVERY: те же задержки, 10 мс успевает."""
        counts = self.play(10)
        self.assertIsNone(self.m.last_servo_error, self.messages[-2:])
        self.assertEqual(len(self.prompts), 1)
        self.assertEqual(len(self.arm.starts), 3)
        self.assertEqual(self.arm.count, sum(counts))
        self.assertFalse(any("в каждой точке" in t for t in self.messages))

    def test_40_ms_keeps_up_through_long_cut(self):
        counts = self.play(40)
        self.assertIsNone(self.m.last_servo_error, self.messages[-2:])
        self.assertEqual(len(self.prompts), 1)
        self.assertEqual(len(self.arm.starts), 3)
        self.assertEqual(self.arm.count, sum(counts))

    def test_jumping_correction_falls_back_to_controller_every_point(self):
        real = self.arm.inverse_kin
        n = [0]

        def jumpy(*a, **k):
            q = real(*a, **k)
            n[0] += 1
            if q is None or n[0] < 3:
                return q
            return (q[0] + (.1 if n[0] % 2 else 0.), *q[1:])           # поправка скачет на 0,1°
        self.arm.inverse_kin = jumpy
        self.play(40)
        self.assertTrue(any("в каждой точке" in t for t in self.messages), self.messages[-3:])

