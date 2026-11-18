"""Arm safety on the web page: jog wall guard, area shift cap, long-move confirmation,
heartbeat loss. Real-time simulation (~40 s)."""
import time
import unittest

import fakes
from fakes import S


class JogWallGuard(unittest.TestCase):
    def tearDown(self):
        self.svc.shutdown()

    def test_calibrated_toward_stops_at_limit_and_away_works(self):
        self.svc, arm = fakes.make_service(calibrated=True, start_dist_mm=300)
        cam = self.svc.cam
        fakes.hold_jog(self.svc, "toward", 6.0, speed=50)
        d = cam.wall_dist()
        self.assertGreaterEqual(d, S.JOG_STOP_MM - 3, "jog went past the wall limit")
        self.assertLessEqual(d, S.JOG_STOP_MM + 8, "jog stopped far before the limit")
        fakes.hold_jog(self.svc, "toward", 1.0, speed=50)
        self.assertAlmostEqual(cam.wall_dist(), d, delta=1.0, msg="toward at the limit must not move")
        fakes.hold_jog(self.svc, "away", 1.0, speed=20)
        self.assertGreater(cam.wall_dist(), d + 10, "away must still work at the limit")

    def test_uncalibrated_crawls_and_stops(self):
        self.svc, arm = fakes.make_service(calibrated=False, start_dist_mm=190)
        fakes.hold_jog(self.svc, "x+", 8.0, speed=50)     # +X = towards the wall, unknown to the service
        self.assertGreaterEqual(self.svc.cam.wall_dist(), S.JOG_STOP_MM - 3)
        self.assertLess(abs(arm.vel[0]), 1e-6)

    def test_release_stops_arm_by_watchdog(self):
        self.svc, arm = fakes.make_service(calibrated=True, start_dist_mm=300)
        for _ in range(5):
            self.svc.heartbeat()
            self.svc.command("jog", dir="right", speed=20)
            time.sleep(0.1)
        time.sleep(1.0)          # no jog_stop: the SpeedL watchdog must stop it
        y = arm.p[1]
        time.sleep(0.5)
        self.assertAlmostEqual(arm.p[1], y, delta=0.05)


class AreaShiftAndLongMove(unittest.TestCase):
    def setUp(self):
        self.svc, self.arm = fakes.make_service(calibrated=True)
        x = self.arm.p[0]
        self.arm.p[:3] = [x, 0.0, 0.0]
        self.svc.command("corner", n=1)
        time.sleep(0.3)
        self.arm.p[:3] = [x, -200.0, 100.0]
        self.svc.command("corner", n=2)
        time.sleep(0.3)
        self.x = x

    def tearDown(self):
        self.svc.command("stop")
        time.sleep(0.2)
        self.svc.shutdown()

    def test_shift_is_capped(self):
        for _ in range(5):
            self.svc.command("shift_area", dx=100)
            time.sleep(0.1)
        time.sleep(0.2)
        self.assertEqual(self.svc.snapshot()["shift_mm"], [300, 0])
        self.assertTrue(any("30 см" in m for m in fakes.last_messages(self.svc, 2)))

    def test_long_first_move_needs_second_click(self):
        self.svc.command("shift_area", dx=300)
        time.sleep(0.2)
        self.arm.p[:3] = [self.x, 0.0, 0.0]          # 30 cm from the new corner 1
        time.sleep(0.1)
        p0 = self.arm.p[:3].copy()
        self.svc.heartbeat()
        self.svc.command("dry_run")
        time.sleep(0.5)
        snap = self.svc.snapshot()
        self.assertIsNone(snap.get("scan"))
        self.assertIsNotNone(snap["confirm"])
        self.assertAlmostEqual(float(abs(self.arm.p[:3] - p0).max()), 0.0, delta=0.1)
        self.svc.heartbeat()
        self.svc.command("dry_run")
        time.sleep(0.5)
        self.assertIsNotNone(self.svc.snapshot().get("scan"))

    def test_short_first_move_starts_at_once(self):
        self.arm.p[:3] = [self.x, -30.0, 20.0]
        self.svc.heartbeat()
        self.svc.command("dry_run")
        time.sleep(0.5)
        self.assertIsNotNone(self.svc.snapshot().get("scan"))

    def test_heartbeat_loss_stops_a_running_move(self):
        self.arm.p[:3] = [self.x, -30.0, 20.0]
        self.svc.heartbeat()
        self.svc.command("dry_run")
        self.assertTrue(fakes.wait_for(lambda: self.svc.snapshot().get("scan") is not None, 3, self.svc))
        t0 = time.monotonic()                         # page goes quiet: no more heartbeats
        while self.svc.snapshot().get("scan") is not None and time.monotonic() - t0 < 8:
            time.sleep(0.1)
        self.assertIsNone(self.svc.snapshot().get("scan"))
        self.assertLess(time.monotonic() - t0, S.HEARTBEAT_TIMEOUT_S + 1.5)


if __name__ == "__main__":
    unittest.main()
