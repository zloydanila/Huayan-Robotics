"""Stops that must not wait: the camera goes quiet while the station drives the arm (every check runs on a
frame); СТОП pressed while the service thread is busy. Real-time simulation (~15 s)."""
import time
import unittest

import fakes
from fakes import S


def silence(cam):
    """From now on the fake camera times out like the real one with no frame (200 ms, None)."""
    def read(timeout_ms=200):
        time.sleep(timeout_ms / 1000.0)
        return None
    cam.read = read


def start_dry_run(svc, arm):
    x = arm.p[0]
    arm.p[:3] = [x, 0.0, 0.0]
    svc.command("corner", n=1)
    time.sleep(0.3)
    arm.p[:3] = [x, -200.0, 100.0]
    svc.command("corner", n=2)
    time.sleep(0.3)
    arm.p[:3] = [x, -30.0, 20.0]
    svc.heartbeat()
    svc.command("dry_run")
    return fakes.wait_for(lambda: svc.snapshot().get("scan") is not None, 3, svc)


class StopNow(unittest.TestCase):
    def tearDown(self):
        self.svc.shutdown()

    def test_stop_does_not_wait_for_a_busy_service_thread(self):
        self.svc, arm = fakes.make_service(calibrated=True)
        self.assertTrue(start_dry_run(self.svc, arm))
        self.assertTrue(fakes.wait_for(lambda: arm.target is not None, 3, self.svc), "no MoveL sent")
        self.svc._cmd_busy = lambda: time.sleep(3.0)     # e.g. a long route check through IK
        self.svc.command("busy")
        time.sleep(0.3)
        self.svc.stop_now()
        self.assertIsNone(arm.target, "the arm must stop at once")
        self.assertTrue(fakes.wait_for(lambda: self.svc._scan is None, 5, self.svc), "the station must tidy up")


class CameraStall(unittest.TestCase):
    def tearDown(self):
        self.svc.command("stop")
        time.sleep(0.2)
        self.svc.shutdown()

    def test_a_running_move_is_stopped(self):
        self.svc, arm = fakes.make_service(calibrated=True)
        self.assertTrue(start_dry_run(self.svc, arm))
        silence(self.svc.cam)
        t0 = time.monotonic()
        stopped = fakes.wait_for(lambda: self.svc._scan is None, S.CAMERA_STALL_S + 2.0, self.svc)
        self.assertTrue(stopped, "the move went on with the camera quiet")
        self.assertLess(time.monotonic() - t0, S.CAMERA_STALL_S + 1.0)
        self.assertIsNone(arm.target, "the MoveL must be stopped on the arm too")
        self.assertTrue(any("камера не присылает кадры" in t for t in fakes.last_messages(self.svc, 5)))

    def test_a_running_demo_is_stopped(self):
        self.svc, arm = fakes.make_service(calibrated=True)
        d = self.svc._demo
        arm.p[:3] = (300, 0, 200)
        d.set_point(arm, 1)
        arm.p[:3] = (500, 0, 200)
        d.set_point(arm, 2)
        self.svc.heartbeat()
        d.start(arm, cycles=5, speed=5, acc=50)
        silence(self.svc.cam)
        self.assertTrue(fakes.wait_for(lambda: d.run is None, S.CAMERA_STALL_S + 2.0, self.svc),
                        "the demo went on with the camera quiet")
        self.assertIsNone(arm.target)

    def test_standing_still_is_only_waiting(self):
        self.svc, arm = fakes.make_service(calibrated=True)
        silence(self.svc.cam)
        time.sleep(S.CAMERA_STALL_S + 1.0)
        self.assertFalse(any("камера" in t for t in fakes.last_messages(self.svc, 5)))
        self.assertEqual(self.svc.snapshot().get("status", "ready"), "ready")


if __name__ == "__main__":
    unittest.main()
