"""Guided Ferret and manual surveys. Use a fake wall and deterministic MoveL endpoints."""
import json
import time
import unittest
from unittest.mock import patch

import numpy as np

import test_milling_machine as fixture
import test_milling_surface as depth
from rawshan.processes.milling import guided, surface_camera, ucs as U
from apps.mill.service import MillService


class GuidedTest(unittest.TestCase):
    def setUp(self):
        self.t = fixture.MachineTest()
        self.t.setUp()
        self.addCleanup(self.t.tearDown)
        self.t.wall(0.)
        self.arm, self.m = self.t.arm, self.t.m
        self.owner = 37
        self.arm.move_to_pose = self.move
        settled = patch.object(guided, "SETTLE", 0)
        settled.start()
        self.addCleanup(settled.stop)

    def move(self, pose, speed_mm_s, acc_mm_s2, radius_mm):
        self.assertEqual(radius_mm, 0)
        self.assertLessEqual(speed_mm_s, 40)
        self.arm.moves.append(tuple(pose))
        self.arm.p[:] = pose

    def cmd(self, name, **args):
        self.m.command("surface_"+name, rev=self.m.surface_rev, **args)
        json.dumps(self.m.snapshot(), allow_nan=False)

    def pump(self):
        for _ in range(500):
            g = self.m.guide
            if not g or g.phase == "wait":
                return
            g.heartbeat(self.owner)
            self.m.tick()
            if self.m.scanning:
                time.sleep(.002)
        self.fail(self.m.snapshot()["surface"])

    def start(self, mode="precise"):
        self.cmd("mode", mode=mode)
        self.cmd("plan", clearance=20)
        self.cmd("start", owner=self.owner)

    def approach(self):
        for _ in range(6):
            self.cmd("step", owner=self.owner, step=-2)
            self.pump()
        self.assertAlmostEqual(self.arm.p[0], 500)

    def test_wall_wait_confirm_retract_and_finish(self):
        self.start()
        self.pump()
        self.assertEqual([p[:3] for p in self.arm.moves], [(480, -100, 180), (480, -25, 100), (488, -25, 100)])
        with self.assertRaises(RuntimeError):
            self.cmd("next", owner=self.owner)  # 12 mm from plane
        for _ in range(10):
            self.m.tick()
        self.assertEqual(len(self.arm.moves), 3)
        for k in range(8):
            self.approach()
            xy = self.arm.p[1:3].copy()
            n = len(self.arm.moves)
            self.cmd("next", owner=self.owner)
            self.pump()
            np.testing.assert_allclose(self.arm.moves[n][:3], [480, *xy], atol=1e-8)
            if k < 7:
                self.assertEqual(self.arm.moves[n+1][0], 480)
        self.assertIsNone(self.m.guide)
        self.assertIsNotNone(self.m.survey.candidate)
        self.assertIsNone(self.m.survey.grid)
        self.assertIsNone(self.m.check)

    def test_local_registration_uses_three_marks_and_locked_translation(self):
        from types import SimpleNamespace
        from apps.mill.server import command_args
        self.arm.p[:3] = 460, -5, 107
        first = surface_camera.Shot(np.full((220, 320), 250.),
                                    SimpleNamespace(cx=25, cy=180, fx=500., fy=500.), np.eye(4), b"preview")
        self.cmd("mode", mode="auto")
        with patch.object(surface_camera, "capture", return_value=first) as capture:
            self.cmd("scan", **command_args("surface_scan", {"marks": True}))
            self.assertTrue(self.t.ticks(lambda: self.m.scanning is None, 2))
            self.assertTrue(capture.call_args.kwargs["raw"])
        with self.assertRaises(RuntimeError):
            self.cmd("anchor", n=1, u=25, v=180)
        for wrong in ([[25,180],[25,20],[225,180]], [[25,180],[225,180],[25,36]]):
            with self.assertRaises(RuntimeError):
                self.cmd("anchor", pixels=wrong)
            self.assertIsNone(self.m.survey.registration)
        pixels = [[25,180],[225,180],[25,20]]
        self.cmd("anchor", **command_args("surface_anchor", {"pixels":pixels}))
        s = self.m.survey
        self.assertAlmostEqual(s.registration[2], 0.)
        self.assertEqual(s.missing, 0)
        np.testing.assert_allclose(s.raw, 0., atol=1e-6)
        self.assertIsNone(s.candidate)
        self.assertIsNone(s.grid)
        second = surface_camera.registered(first, s.registration, [8, 9, 41])
        np.testing.assert_allclose(second.point(25, 180), [3, 2, 1], atol=1e-6)
        self.assertEqual(self.arm.moves, [])

    def test_first_frame_and_automatic_overlap(self):
        self.arm.p[:3] = 460, -5, 107
        first = depth.shot()
        first.depth[:, 170:] = 0
        self.cmd("mode", mode="auto")
        with patch.object(surface_camera, "capture", return_value=first):
            self.cmd("scan")
            self.assertTrue(self.t.ticks(lambda: self.m.scanning is None, 2))
        self.cmd("anchor", n=1, u=25, v=180)
        self.cmd("plan", clearance=20)
        stops = self.m.guide.stops
        self.assertEqual(stops[0][0], "frame")
        self.assertEqual(stops[-1][0], "contact")
        self.assertEqual(len(self.arm.moves), 0)

        def capture(ucs, pose, cancel):
            frame = depth.shot()
            u, v, z = U.to_ucs(ucs, pose[:3])
            self.assertAlmostEqual(z, 40.)
            frame.t[:2] += [u-5, v-7]
            return frame

        with patch.object(surface_camera, "capture", side_effect=capture):
            self.cmd("start", owner=self.owner)
            self.pump()
        self.assertEqual(self.m.survey.missing, 0, self.m.surface_notice)
        self.assertGreater(self.m.survey.views, 1)
        self.assertEqual(self.m.guide.phase, "wait")
        np.testing.assert_allclose(self.arm.p[:3], [488, -25, 115])
        self.approach()
        self.cmd("next", owner=self.owner)
        self.pump()
        self.assertEqual(self.m.guide.phase, "wait")
        self.assertEqual(len(self.m.survey.controls), 1)
        np.testing.assert_allclose(self.arm.p[:3], [488, -6, 103.6])

    def test_no_blind_travel_after_bad_shot(self):
        self.cmd("mode", mode="auto")
        s = self.m.survey
        s.views, s.offset = 1, np.array([0., 0., -250.])
        s.raw[:, :5] = 0
        s.footprint = np.isfinite(s.raw), [0, 0, 45]
        s.evaluate()
        self.cmd("plan", clearance=20)
        self.cmd("start", owner=self.owner)
        with patch.object(surface_camera, "capture", side_effect=RuntimeError("USB")):
            self.pump()
        self.assertIsNone(self.m.guide)
        self.assertIn("USB", self.m.surface_notice)
        self.assertTrue(all(c[0] == 455 for c in self.arm.moves))

    def test_reject_stale_pose_limits_and_clearance(self):
        self.cmd("mode", mode="precise")
        with self.assertRaises(RuntimeError):
            self.cmd("plan", clearance=4)
        self.cmd("plan", clearance=20)
        self.arm.p[1] += 5
        with self.assertRaises(RuntimeError):
            self.cmd("start", owner=self.owner)
        self.cmd("plan", clearance=20)
        self.m.limits = None
        with self.assertRaises(RuntimeError):
            self.cmd("start", owner=self.owner)
        self.assertFalse(self.arm.moves)

    def test_controller_rejects_path_before_motion(self):
        self.arm.inverse_kin = lambda *a: None
        self.start()
        self.pump()
        self.assertFalse(self.m.guiding)
        self.assertFalse(self.arm.moves)
        self.assertIn("кинематики", self.m.surface_notice)

    def test_no_crossing_after_failed_retract(self):
        self.arm.move_to_pose = lambda dest, **kw: self.arm.moves.append(dest)
        self.start()
        self.pump()
        self.assertIsNone(self.m.guide)
        self.assertEqual(len(self.arm.moves), 1)
        self.assertEqual(self.arm.moves[0][:3], (480., -100., 180.))

    def test_bad_contact_only_retracts(self):
        self.cmd("mode", mode="auto")
        s = self.m.survey
        s.raw[:] = 0.
        s.evaluate()
        self.cmd("plan", clearance=20)
        self.cmd("start", owner=self.owner)
        self.pump()
        for _ in range(5):  # confirm at +2 instead of zero
            self.cmd("step", owner=self.owner, step=-2)
            self.pump()
        before = len(self.arm.moves)
        self.cmd("next", owner=self.owner)
        self.pump()
        self.assertIn("расходится", self.m.surface_notice)
        self.assertEqual(len(self.arm.moves), before+1)
        np.testing.assert_allclose(self.arm.moves[-1][:3], [480., -25., 115.])
        self.assertIsNone(self.m.guide)
        self.assertIsNone(s.candidate)

    def test_incomplete_capture_does_not_invent_new_motion(self):
        self.cmd("mode", mode="auto")
        s = self.m.survey
        s.views, s.offset = 1, np.array([0., 0., -250.])
        s.raw[:, :5] = 0.
        s.footprint = np.isfinite(s.raw), [0, 0, 45]
        s.evaluate()
        self.cmd("plan", clearance=20)
        self.cmd("start", owner=self.owner)
        incomplete = depth.shot()
        incomplete.depth[:, 245:] = 0
        with patch.object(surface_camera, "capture", return_value=incomplete):
            self.pump()
        self.assertIsNone(self.m.guide)
        self.assertEqual(s.views, 2)
        self.assertGreater(s.missing, 0)
        self.assertIn("неполная", self.m.surface_notice)
        self.assertTrue(all(c[0] == 455 for c in self.arm.moves))

    def test_owner_heartbeat_and_stop(self):
        self.start()
        g = self.m.guide
        g.heartbeat(99)
        self.m.tick()
        self.assertFalse(self.arm.moves)
        self.pump()
        before = len(self.arm.moves)
        with self.assertRaises(RuntimeError):
            self.cmd("step", owner=99, step=-.5)
        with self.assertRaises(RuntimeError):
            self.cmd("step", owner=self.owner, step=-10)
        with self.assertRaises(RuntimeError):
            self.m.command("zero_reset")
        with self.assertRaises(RuntimeError):
            self.cmd("touch")
        svc = MillService.__new__(MillService)
        svc.machine, svc.arm, svc.status = self.m, self.arm, "ready"
        svc._jog_until = 0
        with self.assertRaises(RuntimeError):
            svc._jog_ready()
        g.last_seen -= 3
        svc.heartbeat(self.owner)  # late heartbeat cannot rearm
        svc._watchdog()
        self.assertIsNone(self.m.guide)
        self.assertEqual(len(self.arm.moves), before)
        self.cmd("plan", clearance=20)
        self.cmd("start", owner=self.owner)
        self.m.command("stop")
        self.m.tick()
        self.assertIsNone(self.m.guide)
        self.assertEqual(len(self.arm.moves), before)

    def hold(self, d, speed=10):
        self.m.command("surface_hold", rev=self.m.surface_rev, owner=self.owner, dir=d, speed=speed)

    def test_stop_during_hold_ik_prevents_movel(self):
        self.start()
        self.pump()
        stopped = False
        self.m.stop_requested = lambda: stopped

        def ik(*args):
            nonlocal stopped
            stopped = True
            return [0.] * 6

        with patch.object(self.arm, "inverse_kin", side_effect=ik), patch.object(self.arm, "move_to_pose") as move:
            with self.assertRaisesRegex(RuntimeError, "СТОП"):
                self.hold("z-")
            move.assert_not_called()
        self.assertIsNone(self.m.guide)

    def test_expired_hold_during_ik_is_not_sent(self):
        self.start()
        self.pump()
        with patch.object(guided.time, "monotonic", return_value=time.monotonic()) as clock:
            def slow_ik(*args):
                clock.return_value += guided.HOLD_WATCHDOG + .01
                return [0.] * 6

            self.arm.inverse_kin = slow_ik
            with patch.object(self.arm, "move_to_pose") as move, self.assertRaisesRegex(RuntimeError, "удержание"):
                self.hold("z-")
            move.assert_not_called()
        self.assertIsNone(self.m.guide)

    def test_stop_during_hold_movel_stops_again_before_returning(self):
        self.start()
        self.pump()
        events = []
        self.m.stop_requested = lambda: "request" in events
        self.arm.stop = lambda: events.append("stop")

        def move(*args, **kwargs):
            events.append("request")
            self.arm.stop()  # Immediate STOP in the HTTP thread, before MoveL returns.
            events.append("accepted")

        self.arm.move_to_pose = move
        with self.assertRaisesRegex(RuntimeError, "СТОП"):
            self.hold("z+")
        self.assertEqual(events, ["request", "stop", "accepted", "stop"])
        self.assertIsNone(self.m.guide)

    def test_hold_movel_past_watchdog_stops_without_another_tick(self):
        self.start()
        self.pump()
        with patch.object(guided.time, "monotonic", return_value=time.monotonic()) as clock:
            def slow_move(*args, **kwargs):
                clock.return_value += guided.HOLD_WATCHDOG + .01

            self.arm.move_to_pose = slow_move
            with patch.object(self.arm, "stop") as stop, self.assertRaisesRegex(RuntimeError, "удержание"):
                self.hold("z-")
            stop.assert_called_once()
        self.assertIsNone(self.m.guide)

    def test_hold_retry_only_while_page_alive(self):
        self.start()
        self.pump()
        with patch.object(self.arm, "move_to_pose", side_effect=RuntimeError("code=20018")):
            self.hold("z-")
        self.assertEqual(self.m.guide.phase, "wait")

        def delayed_rejection(*args, **kwargs):
            self.m.guide.last_seen -= guided.HEARTBEAT
            raise RuntimeError("code=49606")

        self.arm.move_to_pose = delayed_rejection
        with self.assertRaisesRegex(RuntimeError, "связь"):
            self.hold("z-")
        self.assertIsNone(self.m.guide)

    def test_hold_unconfirmed_movel_aborts_and_keeps_controller_error(self):
        self.start()
        self.pump()
        error = RuntimeError("MoveL timeout")
        with patch.object(self.arm, "move_to_pose", side_effect=error), patch.object(self.arm, "stop") as stop:
            with self.assertRaises(RuntimeError) as raised:
                self.hold("z-")
            self.assertIs(raised.exception, error)
            stop.assert_called_once()
        self.assertIsNone(self.m.guide)

    def test_hold_moves_only_along_part_z_and_stops_on_release(self):
        self.start()
        self.pump()
        rpy, yz = tuple(self.arm.p[3:6]), tuple(self.arm.p[1:3])
        sent = []

        def move(pose, speed_mm_s, acc_mm_s2, radius_mm):
            sent.append((tuple(pose), speed_mm_s))
            self.arm.p[:] = pose
            self.arm.p[0] = 500.          # touched the wall: the operator releases here
        self.arm.move_to_pose = move
        stops = []
        self.arm.stop = lambda: stops.append(1)
        with self.assertRaises(RuntimeError):
            self.hold("z-", speed=5)      # only the panel speeds
        with self.assertRaises(RuntimeError):
            self.m.command("surface_hold", rev=self.m.surface_rev, owner=99, dir="z-", speed=10)
        self.hold("z-")
        self.hold("z-")                   # repeats only extend the watchdog
        self.assertEqual(len(sent), 1)
        dest, speed = sent[0]
        self.assertEqual(speed, 10)
        self.assertAlmostEqual(dest[0], 506)          # never deeper than 6 mm below the plane
        np.testing.assert_allclose(dest[1:3], yz, atol=1e-8)
        np.testing.assert_allclose(dest[3:6], rpy, atol=1e-12)
        g = self.m.guide
        self.assertEqual(g.phase, "hold")
        with self.assertRaises(RuntimeError):
            self.cmd("next", owner=self.owner)        # not while moving
        self.m.command("surface_release", rev=0, owner=self.owner)
        g.sent -= 1
        g.heartbeat(self.owner)
        self.m.tick()
        self.assertEqual(stops, [1])
        g.stopped_at -= 1
        self.m.tick()
        self.assertEqual(g.phase, "wait")
        self.arm.move_to_pose = self.move
        self.cmd("next", owner=self.owner)            # the touch is where the hold stopped
        self.pump()
        self.assertEqual(self.m.guide.index, 1)
        self.assertEqual(self.m.guide.phase, "wait")

    def test_release_wins_over_delayed_hold_requests(self):
        self.start()
        self.pump()
        rev = self.m.surface_rev
        self.m.command("surface_release", owner=self.owner, rev=rev)
        with self.assertRaisesRegex(RuntimeError, "Ожидание"):
            self.m.command("surface_hold", owner=self.owner, rev=rev, dir="z-", speed=10)
        self.assertEqual(self.m.guide.phase, "wait")
        self.hold("z-")
        self.m.command("surface_release", owner=self.owner, rev=rev)
        self.hold("z-")
        self.assertEqual(self.m.guide.hold_until, 0.)

    def test_hold_watchdog_and_zone(self):
        self.start()
        self.pump()
        self.arm.move_to_pose = lambda pose, **kw: None   # still moving towards the target
        stops = []
        self.arm.stop = lambda: stops.append(1)
        self.hold("z-")
        self.arm.is_motion_done = lambda: False
        g = self.m.guide
        g.sent -= 1
        g.heartbeat(self.owner)
        self.m.tick()
        self.assertEqual(stops, [])                  # the page keeps repeating
        g.hold_until = time.monotonic() - .01         # no repeat from the page
        self.m.tick()
        self.assertEqual(stops, [1])
        self.arm.p[1] += 1.                           # something pushed the arm sideways
        self.m.tick()
        self.assertIsNone(self.m.guide)

    def test_step_tolerates_settling_sideways(self):
        """2026-12-18: СТОП «Исходная поза изменилась на 0.085 мм (допуск 0.04, Ручной шаг Z)» -- рука качается."""
        self.start()
        self.pump()
        g = self.m.guide
        real = self.arm.move_to_pose

        def move(dest, **kw):
            real(dest, **kw)
            self.arm.p[1] += .085                                # шаг по Z выполнен, вбок -- качание
        self.arm.move_to_pose = move
        self.cmd("step", owner=self.owner, step=-.1)
        self.pump()
        self.assertIs(self.m.guide, g)
        self.assertEqual(g.phase, "wait")

    def test_revision_and_unconfirmed_step(self):
        self.start()
        self.pump()
        rev = self.m.surface_rev
        self.arm.move_to_pose = lambda dest, **kw: None
        self.cmd("step", owner=self.owner, step=-.1)
        with self.assertRaises(RuntimeError):
            self.m.command("surface_step", owner=self.owner, step=-.1, rev=rev)
        self.pump()
        self.assertIsNone(self.m.guide)
        self.assertFalse(self.m.survey.controls)
