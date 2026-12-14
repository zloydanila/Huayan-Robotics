"""Stops that must not wait: the camera goes quiet while the station drives the arm (every check runs on a
frame); СТОП pressed while the service thread is busy. Real-time simulation (~15 s)."""
import threading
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
    # Do not move the fake arm to the next corner until the worker has recorded this one.
    for n, pos in enumerate(([x, 0.0, 0.0], [x, -200.0, 100.0]), 1):
        arm.p[:3] = pos
        svc.command("corner", n=n)
        if not fakes.wait_for(lambda: svc.snapshot().get("corners", [None, None])[n - 1] == pos,
                              3, svc, step=0.02):
            return False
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
        # The worker publishes the log after stopping the arm. Keep the movement deadline above.
        self.assertTrue(fakes.wait_for(
            lambda: any("камера не присылает кадры" in t for t in fakes.last_messages(self.svc, 5)),
            1, self.svc, step=0.02))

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


class StopSignal(unittest.TestCase):
    """The stop flag: a loop that is already running (a route check through IK) must see it and stop, and a
    command that was queued before СТОП must not start work after it."""

    def tearDown(self):
        self.svc.shutdown()

    def test_stop_breaks_a_long_reach_check(self):
        self.svc, arm = fakes.make_service(calibrated=True)
        started = threading.Event()

        def slow_check():                    # ~50 s if nobody stops it, like ~600 IK calls on the controller
            started.set()
            for _ in range(5000):
                time.sleep(0.01)
                yield 0

        self.svc._reach = dict(job=slow_check(), kind="check", plan=None, done=0, total=5000)
        errors = []

        def run():
            try:
                self.svc._reach_to_end()
            except RuntimeError as e:
                errors.append(e)

        t = threading.Thread(target=run, name="reach-check")
        t.start()
        self.assertTrue(started.wait(2.0), "the check never started")
        t0 = time.monotonic()
        self.svc.stop_now()
        t.join(3.0)
        self.assertFalse(t.is_alive(), "the reach check went on after СТОП")
        self.assertLess(time.monotonic() - t0, 1.0)
        self.assertTrue(errors, "the loop ended without saying it was stopped")
        self.assertIsNone(self.svc._reach)

    def test_a_command_queued_before_stop_is_not_run_after_it(self):
        self.svc, arm = fakes.make_service(calibrated=True)
        calls = []
        self.svc._cmd_busy = lambda: (time.sleep(0.8), calls.append("busy"))
        self.svc._cmd_probe = lambda: calls.append("probe")
        self.svc.command("busy")
        time.sleep(0.15)                     # busy is running now; probe is already in the queue
        self.svc.command("probe")
        self.svc.stop_now()
        time.sleep(1.5)
        self.assertEqual(calls, ["busy"], "a command queued before СТОП started work after it")

    def test_shutdown_stops_the_arm_at_once(self):
        self.svc, arm = fakes.make_service(calibrated=True)
        self.assertTrue(start_dry_run(self.svc, arm))
        self.assertTrue(fakes.wait_for(lambda: arm.target is not None, 3, self.svc), "no MoveL sent")
        self.svc.shutdown()
        self.assertIsNone(arm.target, "the MoveL was left to the controller on shutdown")


if __name__ == "__main__":
    unittest.main()
