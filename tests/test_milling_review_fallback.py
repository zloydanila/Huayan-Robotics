"""Reproduce the switch to full IK between sampled warm-up and ServoEsJ start."""
import unittest
from unittest.mock import patch

import test_milling_servo_latency as fixture


class LateFallback(unittest.TestCase):
    def approach(self, at, *, fast=False, period=10, latency=.0208, speed=45, standalone=False):
        case = fixture.ServoLatency()
        self.addCleanup(case.doCleanups)
        case.setUp()
        m, arm, clock = case.m, case.arm, case.clock
        m.set_speed(speed)
        m.run(period_ms=period, servo_fast=fast)
        if m._confirm:
            m.run(period_ms=period, servo_fast=fast)
        sv = m.job["servo"]
        if standalone:
            sv["chunks"] = sv["chunks"][:1]
        count = len(sv["chunks"][0]["poses"])
        original_ik = arm.inverse_kin
        original_rpc = arm.transport.sendAndRecv
        original_model = fixture.M.KIN.ik
        failures = []

        def ik(*a):
            clock.sleep(latency)
            return original_ik(*a)

        def rpc(command, result):
            clock.sleep(.063 if command.startswith("PushServoEsJ,") else .013)
            return original_rpc(command, result)

        def model(*a, **kw):
            if sv.get("k_raw") == at and sv["ik_stats"]["mode"] == "sampled":
                failures.append(at)
                return None
            return original_model(*a, **kw)

        arm.inverse_kin = ik
        arm.transport.sendAndRecv = rpc
        with patch.object(fixture.M.KIN, "ik", model):
            for _ in range(500):
                clock.sleep(.012 + (0 if m.servo_fast_pending else .005 if m.calculation_pending else .05))
                m.tick()
                if not m.job or sv["ci"] != 0:
                    break
            else:
                self.fail("First approach stalled")
        self.assertEqual(failures, [at])
        return m.last_servo_error, arm, count

    def check_rejected(self, at, fast, speed=45):
        error, arm, count = self.approach(at, fast=fast, speed=speed)
        self.assertFalse(arm.starts, f"Started and sent {arm.count}/{count} poses")
        self.assertFalse(error["started"])
        self.assertEqual(error["ik"]["at"], at)
        self.assertGreaterEqual(error["ik"]["full_calls"], 8)
        self.assertAlmostEqual(error["ik"]["full_per_s"], 48.1)
        self.assertIn("Участок не запущен", error["reason"])

    def test_seven_full_calls_at_initial_warmup(self):
        self.check_rejected(101, False)

    def test_fast_seven_full_calls_at_initial_warmup(self):
        self.check_rejected(101, True)

    def test_fallback_during_push_before_eight_samples(self):
        self.check_rejected(121, False)

    def test_fast_fallback_during_push_before_eight_samples(self):
        self.check_rejected(111, True)

    def test_slow_eighth_response_during_final_solve_before_long_cut(self):
        self.check_rejected(141, False, speed=60)

    def test_complete_standalone_chunk_needs_no_more_ik(self):
        error, arm, count = self.approach(141, speed=60, standalone=True)
        self.assertIsNone(error)
        self.assertEqual(len(arm.starts), 1)
        self.assertEqual(arm.count, count)

    def test_fast_controller_still_completes_approach(self):
        error, arm, count = self.approach(111, latency=.002)
        self.assertIsNone(error)
        self.assertEqual(len(arm.starts), 1)
        self.assertEqual(arm.count, count)

    def test_slow_period_still_completes_approach(self):
        error, arm, count = self.approach(61, period=40)
        self.assertIsNone(error)
        self.assertEqual(len(arm.starts), 1)
        self.assertEqual(arm.count, count)
