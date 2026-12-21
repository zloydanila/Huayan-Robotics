"""10 ms ServoEsJ through the production command and service loop, with a virtual CPS receiver."""
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
from fastapi.testclient import TestClient

from apps.mill import service
from apps.mill.server import create_app
from experiments.milling.servo_cycle_sim import Clock, M, P, ReplayArm, kin, paths, sim
from rawshan.hw.arm import elfin_arm


FAST = dict(period_ms=10, servo_fast=True)
PART = "G21 G90\nG0 Z5\nM3\nG0 X2 Y2\nG1 Z-0.4 F100\nG1 X50 F420\nY30\nG0 Z5\nM5\nM30\n"


class FastServo(unittest.TestCase):
    def machine(self):
        tmp = self.enterContext(tempfile.TemporaryDirectory())
        clock = Clock()
        self.enterContext(patch.object(paths, "MILLING_DIR", tmp))
        for module in (sim, M, elfin_arm):
            self.enterContext(patch.object(module, "time", clock))
        arm = ReplayArm((600., 0, 300., 180., 0., 0.), 2000.)
        m = M.Machine(arm, lambda *args: None, str(Path(tmp, "settings.json")))
        m.on_connect()
        m._store["limits"].update(rapid=300., acc=2500.)
        m.open_program(P.save("test.nc", PART))
        for i, p in enumerate(((790, 0), (890, 0), (790, 80), (890, 80)), 1):
            arm.p[:3] = (*p, 148)
            m.ucs_point(i)
        m.tool_axis_from_points()
        arm.p[:3] = (600., 0, 300.)
        arm.use_kinematics(kin)
        arm.recorded = []
        m.set_mode("servo")
        m.set_speed(100)
        m.start_check()
        for _ in range(100):
            clock.sleep(.005)
            m.tick()
            if not m._check_job:
                break
        self.assertEqual(m.check["worst"], "ok")
        return m, arm, clock

    def test_api_checks_fast_before_enqueue(self):
        svc = Mock()
        url = "/mill/api/cmd/run"
        bad = [dict(period_ms=10, servo_fast=v) for v in ("false", 0, 1, None)]
        bad += [dict(servo_fast=True), dict(servo_fast=True, period_ms=20),
                dict(servo_fast=True, period_ms=40), dict(**FAST, force=1)]
        with TestClient(create_app(service=svc, pendant=False)) as client:
            for args in bad:
                self.assertEqual(client.post(url, json=dict(lift=10, **args)).status_code, 400, args)
            svc.command.assert_not_called()
            for body in (dict(lift=10, **FAST), dict(lift=0, **FAST), dict(lift=10, period_ms=10),
                         dict(lift=10, period_ms=10, servo_fast=False)):
                self.assertEqual(client.post(url, json=body).status_code, 200, body)
                svc.command.assert_called_with("run", **body)

    def test_machine_rejects_bad_options_before_confirmation(self):
        m, arm, _ = self.machine()
        for args in (dict(servo_fast=True), dict(servo_fast=1, period_ms=10),
                     dict(servo_fast="true", period_ms=10), dict(servo_fast=True, period_ms=20),
                     dict(servo_fast=True, period_ms=40), dict(**FAST, force=1)):
            with self.assertRaises((RuntimeError, ValueError), msg=args):
                m.run(lift=10, **args)
        m.set_mode("queue")
        with self.assertRaises((RuntimeError, ValueError)):
            m.command("run", lift=10, **FAST)
        self.assertIsNone(m._confirm)
        self.assertIsNone(m.job)
        self.assertFalse(arm.starts or arm.packets)

    def test_fresh_confirmation_and_immutable_selection(self):
        m, arm, _ = self.machine()
        m.command("run", lift=10, period_ms=10)
        m.command("run", lift=10, **FAST)
        self.assertIsNone(m.job)
        m.command("run", lift=10, **FAST)
        self.assertIs(m.job["servo"]["servo_fast"], True)
        self.assertTrue(m.servo_fast_pending)
        self.assertIsNone(m.snapshot()["run"]["servo"]["min_buffer_points"])
        with self.assertRaises(RuntimeError):
            m.command("run", lift=10, period_ms=10, servo_fast=False)
        self.assertIs(m.snapshot()["run"]["servo"]["servo_fast"], True)
        m.stop()
        self.assertFalse(m.servo_fast_pending)
        self.assertFalse(arm.starts or arm.packets)

    def test_slow_ik_still_rejected_before_first_packet(self):
        # Keep the original 14.9 ms per pose and also exhaust the sampled solver's budget.
        for stride in (1, M.SV.IK_EVERY):
            with self.subTest(stride=stride), patch.object(M.SV, "IK_EVERY", stride):
                self._slow_ik_rejected(.0149 * stride)

    def _slow_ik_rejected(self, delay):
        m, arm, clock = self.machine()
        m.run(**FAST)
        m.run(**FAST)
        original = arm.inverse_kin

        def slow(*args):
            clock.sleep(delay)
            return original(*args)

        arm.inverse_kin = slow
        for _ in range(100):
            clock.sleep(.012)
            m.tick()
            if m.job is None:
                break
        self.assertIsNone(m.job)
        error = m.snapshot()["last_servo_error"]
        self.assertIs(error["servo_fast"], True)
        self.assertLess(error["ik_per_s"], 100)
        self.assertFalse(error["started"] or arm.starts or arm.packets)
        self.assertIsNone(m.resume_at)

    def test_stop_during_prefill_cannot_start(self):
        m, arm, clock = self.machine()
        m.run(**FAST)
        m.run(**FAST)
        m.stop_requested = lambda: arm.packets > 0
        for _ in range(30):
            clock.sleep(.012)
            m.tick()
            if arm.packets:
                break
        self.assertEqual(arm.packets, 1)
        self.assertFalse(arm.starts)
        self.assertFalse(m.servo_fast_pending)
        m.stop()
        self.assertIsNone(arm.servo)
        self.assertFalse(m.servo_fast_pending)

    def test_lost_browser_stops_fast_prefill(self):
        m, arm, clock = self.machine()
        m.run(**FAST)
        m.run(**FAST)
        self.assertTrue(m.servo_fast_pending)
        loop = SimpleNamespace(machine=m, _last_heartbeat=clock.now, _stop_after_error=m.abort,
                               _jog_until=0, _orient_fix=False)
        clock.sleep(service.HEARTBEAT_TIMEOUT_S + .01)
        with patch.object(service, "time", clock):
            service.MillService._watchdog(loop)
        self.assertIsNone(m.job)
        self.assertFalse(m.servo_fast_pending or arm.starts or arm.packets)
        self.assertIs(m.last_servo_error["servo_fast"], True)

    def test_start_ack_and_stale_counters_cannot_hide_empty_buffer(self):
        # Slower approach acceleration can require a refill before the M3 pause too.
        for fault, stage in (("start", 3), ("counter", 1), ("counter", 3)):
            with self.subTest(fault=fault, stage=stage):
                m, arm, clock = self.machine()
                m.run(**FAST)
                m.run(**FAST)
                begin, read = arm.servo_begin, arm.servo_can_push
                before = []

                def start(dt, lookahead):
                    begin(dt, lookahead)
                    if len(arm.starts) == stage:
                        before.append(arm.count)
                        if fault == "start":
                            clock.sleep(arm.starts[-1] * dt + .01)

                def can_push(size):
                    ready = read(size)
                    if fault == "counter" and len(arm.starts) == stage and m.job["servo"]["started"] is not None:
                        # Last packet not counted, all acknowledged points consumed.
                        count = m.job["servo"]["k_push"] - 1
                        arm.servo_state_before = (0, count, count)
                        return False
                    return ready

                arm.servo_begin, arm.servo_can_push = start, can_push
                for _ in range(500):
                    clock.sleep(.012 if m.servo_fast_pending else .05)
                    m.tick()
                    if m.job is None:
                        break
                    if m.job["paused"]:
                        m.command("resume")
                self.assertEqual(len(arm.starts), stage)
                self.assertEqual(before, [arm.count])
                self.assertIsNone(m.job)
                self.assertIsNone(m.resume_at)
                self.assertIsNone(arm.servo)
                self.assertIn("Поздний ответ Start" if fault == "start" else "нет подтверждённого",
                              m.last_servo_error["reason"])

    def test_late_push_during_motion_aborts_immediately_without_retry(self):
        for stage in (1, 3):
            with self.subTest(stage=stage):
                self._late_push(stage)

    def _late_push(self, stage):
        m, arm, clock = self.machine()
        m.run(**FAST)
        m.run(**FAST)
        original = arm.servo_push
        delayed = []

        def push(points):
            original(points)
            sv = m.job["servo"]
            if len(arm.starts) == stage and sv["started"] is not None:
                delayed.append(arm.count)
                clock.sleep(2.5)  # acknowledgement arrives after the previous buffer expired

        arm.servo_push = push
        for _ in range(500):
            clock.sleep(.012 if m.servo_fast_pending else .05)
            m.tick()
            if delayed or m.job is None:
                break
            if m.job["paused"]:
                m.command("resume")
        self.assertEqual(len(arm.starts), stage)
        self.assertEqual(delayed, [arm.count])
        self.assertIsNone(m.job)
        self.assertIsNone(m.check)
        self.assertIsNone(m.resume_at)
        self.assertIsNone(arm.servo)
        error = m.last_servo_error
        self.assertTrue(error["servo_fast"] and error["started"])
        self.assertEqual(error["phase"], "PushServoEsJ")
        self.assertIn("Поздний ответ", error["reason"])
        self.assertGreater(error["min_buffer_points"], 0)
        m.tick()
        self.assertEqual(delayed, [arm.count])

    def play(self, fast):
        m, arm, clock = self.machine()
        args = FAST if fast else dict(period_ms=10)  # legacy clients send no flag
        m.command("run", lift=0, **args)
        self.assertIsNone(m.job)
        m.command("run", lift=0, **args)
        poses = [c["poses"] for c in m.job["servo"]["chunks"]]
        counts = [len(chunk) for chunk in poses]
        self.assertEqual(len(counts), 3)
        requests, buffers, sleeps, commands, watchdog = [], [], [], [], []
        solve, rpc = arm.inverse_kin, arm.transport.sendAndRecv

        def ik(pose, seed, tcp):
            requests.append((tuple(pose), tuple(seed), tuple(tcp)))
            clock.sleep(.004)
            return solve(pose, seed, tcp)

        def transfer(command, result):
            clock.sleep(.063 if command.startswith("PushServoEsJ,") else .013)
            code = rpc(command, result)
            if command.startswith("ReadServoEsJState,") and m.job["servo"]["started"] is not None:
                buffers.append(int(result[2]) - int(result[1]))
            return code

        arm.inverse_kin, arm.transport.sendAndRecv = ik, transfer

        def handle():
            commands.append(clock.now)
            if m.job["paused"]:
                m.command("resume")
            clock.sleep(.012)  # simulated pose read and other service work

        def sleep(seconds):
            sleeps.append((m.calculation_pending, seconds))
            if seconds:
                self.assertFalse(m.servo_fast_pending)
            clock.sleep(seconds)

        loop = SimpleNamespace(machine=m, _running=True, _stopping=threading.Event(), status="ready",
                               _jog_until=0, _orient_fix=False, stock=SimpleNamespace(busy=False),
                               calib=service.calibration.Wizard(),
                               _watchdog=lambda: watchdog.append(clock.now), _handle_commands=handle,
                               _disconnect=lambda: None)
        pauses, pending = [], []

        def update():
            self.assertLess(len(commands), 3000)
            loop._running = m.job is not None
            if loop._running:
                status = m.snapshot()["run"]["servo"]
                self.assertIs(status["servo_fast"], fast)
                self.assertEqual(status["period_ms"], 10)
                self.assertEqual(status["min_buffer_points"], min(buffers, default=None))
                if m.job["paused"]:
                    self.assertFalse(m.servo_fast_pending)
                    pauses.append(m.job["prompt"])
                if m.calculation_pending:
                    # At a chunk boundary, M3 can still be outstanding before paused is set.
                    job, sv = m.job, m.job["servo"]
                    k = sv["chunks"][sv["ci"]]["pause_k"]
                    if k is None or k in job["asked"]:
                        self.assertIs(m.servo_fast_pending, fast)
                        pending.append(clock.now)
                    else:
                        self.assertFalse(m.servo_fast_pending)

        loop._update_snapshot = update
        with patch.object(service, "time", SimpleNamespace(sleep=sleep)):
            service.MillService._loop(loop)
        self.assertIsNone(m.last_servo_error)
        self.assertEqual(len(watchdog), len(commands))
        self.assertEqual(len(pauses), 1)
        self.assertTrue(pending)
        self.assertIn((False, service.TICK_S), sleeps)
        if not fast:
            self.assertGreaterEqual(sleeps.count((True, service.CHECK_TICK_S)), len(pending))
        self.assertGreater(min(buffers), 0)
        self.assertEqual(len(arm.starts), len(counts))
        self.assertEqual(arm.count, sum(counts))
        # Controller anchors include both endpoints and the short final block of each chunk.
        expected = [tuple(chunk[k]) for chunk in poses
                    for k in [*range(0, len(chunk) - 1, M.SV.IK_EVERY), len(chunk) - 1]]
        self.assertEqual([pose for pose, seed, tcp in requests], expected)
        if M.SV.IK_EVERY == 1:
            self.assertEqual(len(requests), sum(counts))
        else:
            self.assertLess(len(requests), sum(counts))
        return requests, [np.vstack(packets) for packets in arm.recorded]

    def test_service_keeps_watchdog_m3_and_every_joint_command(self):
        for stride in (1, M.SV.IK_EVERY):
            with self.subTest(stride=stride), patch.object(M.SV, "IK_EVERY", stride):
                normal, before = self.play(False)
                fast, after = self.play(True)
                self.assertEqual(fast, normal)
                for classic, accelerated in zip(before, after, strict=True):
                    np.testing.assert_array_equal(accelerated, classic)
