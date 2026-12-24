"""Проверка пути на SimArm с воспроизводимым временем запросов к контроллеру."""
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from apps.mill import service
from rawshan.core import paths
from rawshan.processes.milling import check, machine, programs, ucs
from rawshan.station.sim.arm import SimArm


PART = "G21 G90\nG0 Z6\nG0 X2 Y2\nG1 Z-0.2 F300\nX95\nY95\nX2\nY2\nG0 Z6\nM30\n"


class CheckSpeed(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        directory = patch.object(paths, "MILLING_DIR", tmp.name)
        directory.start()
        self.addCleanup(directory.stop)
        self.arm = SimArm((50, 0, 0, 180, 0, 0))
        self.m = machine.Machine(self.arm, lambda *a: None, str(Path(tmp.name, "test.json")))
        self.m.on_connect()
        for n, pos in enumerate(((50, 0, 0), (50, 100, 0), (-50, 0, 0)), 1):
            self.arm.p[:3] = pos
            self.m.ucs_point(n)
        self.m.tool_axis_from_points()
        self.m.open_program(programs.save("test.nc", PART))
        self.m.tick()

    def test_transform_matches_individual_ucs_points(self):
        frame = (-698.576, -177.959, 137.693, -.04, .3804, 90.0058)
        program, _ = programs.parse_saved("test.nc")
        route, marks, _ = check.program_route(program, frame)
        for (pose, _, _), (_, point) in zip(route, marks):
            self.assertEqual(list(pose[:3]), ucs.from_ucs(frame, point))

    def test_service_returns_to_commands_without_sleep_or_ik_changes(self):
        m = self.m
        solve, read = self.arm.inverse_kin, self.arm.read_tcp_pose
        expected, calls, poses, watchdog, sleeps = [], [], [], [], []

        def reference(p, seed, tcp):
            expected.append((tuple(p), tuple(seed), tuple(tcp)))
            return solve(p, seed, tcp)

        self.arm.inverse_kin = reference
        m.start_check()
        while m._check_job:
            m.tick()
        baseline = m.check
        self.assertGreater(len(expected), 50)

        now = 0.
        delay = .0125

        def slow_ik(p, seed, tcp):
            nonlocal now
            now += delay
            calls.append((tuple(p), tuple(seed), tuple(tcp)))
            return solve(p, seed, tcp)

        def slow_read():
            nonlocal now
            poses.append(now)
            now += delay
            return read()

        self.arm.inverse_kin = slow_ik
        self.arm.read_tcp_pose = slow_read
        loop = SimpleNamespace(machine=m, _running=True, _stopping=threading.Event(), status="ready",
                               _jog_until=0, _orient_fix=False, stock=SimpleNamespace(busy=False), level=SimpleNamespace(busy=False),
                               calib=service.calibration.Wizard(),
                               _watchdog=lambda: watchdog.append(now), _handle_commands=lambda: None,
                               _disconnect=lambda: None)

        def update():
            loop._running = m._check_job is not None
            self.assertLess(len(watchdog), 1000)

        loop._update_snapshot = update
        with patch.object(machine, "time", SimpleNamespace(monotonic=lambda: now)), \
                patch.object(service, "time", SimpleNamespace(sleep=lambda s: sleeps.append(loop._running))):
            m.start_check()
            poses.clear()
            service.MillService._loop(loop)
        self.assertNotIn(True, sleeps)
        self.assertEqual(calls, expected)
        for key in ("counts", "worst", "calls", "issues", "j6"):
            self.assertEqual(m.check[key], baseline[key])
        timing = m.check["timing"]
        self.assertEqual(timing["ik_calls"], len(calls))
        self.assertAlmostEqual(timing["ik_s"], len(calls) * delay, delta=.001)
        for key in ("ik_p50_ms", "ik_p95_ms", "ik_max_ms"):
            self.assertEqual(timing[key], 12.5)
        self.assertNotIn("ik_times", timing)
        self.assertEqual(timing["ticks"], len(watchdog))
        self.assertGreater(len(poses), 1)
        self.assertLess(len(poses), len(watchdog))
        self.assertLessEqual(max(b - a for a, b in zip(poses, poses[1:])), machine.CHECK_LIVE_S + delay + 1e-6)
        self.assertFalse(self.arm.moves or self.arm.queued or self.arm.servo_log)

    def test_stop_between_initial_and_first_route_ik(self):
        stopped = threading.Event()
        self.m.stop_requested = stopped.is_set

        def stop_after_first(p, seed, tcp):
            self.assertFalse(stopped.is_set())
            stopped.set()
            return seed

        with patch.object(self.arm, "inverse_kin", side_effect=stop_after_first) as solve:
            self.m.start_check()
            self.m.tick()
        self.assertEqual(solve.call_count, 1)
        self.assertIsNone(self.m._check_job)
        self.assertIsNone(self.m.check)

    def test_program_replaced_in_last_batch_is_not_approved(self):
        solve = self.arm.inverse_kin

        def replace(p, seed, tcp):
            programs.save("test.nc", PART.replace("X95", "X94"))
            self.arm.inverse_kin = solve
            return solve(p, seed, tcp)

        self.arm.inverse_kin = replace
        self.m.start_check()
        while self.m._check_job:
            self.m.tick()
        self.assertIsNone(self.m.check)
        self.assertIn("Программа изменилась", self.m.surface_notice)
