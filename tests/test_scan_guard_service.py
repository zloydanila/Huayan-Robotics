"""Look-ahead guard in the service: a pipe appearing at the edge of the depth picture during a
dry run stops it before the arm gets there; a clean wall does not. Fake hardware (~15 s)."""
import time
import unittest

import fakes
from test_scan_flow import press


class GuardInService(unittest.TestCase):
    def setUp(self):
        self.svc, self.arm = fakes.make_service(calibrated=True)
        self.pipe = False
        read = self.svc.cam.read

        def read_with_pipe(timeout_ms=200):
            f = read(timeout_ms)
            if f is not None and self.pipe:
                f.depth_mm[:, 1100:] = f.depth_mm[400, 640] - 90.0     # 9 cm pipe at the right edge
            return f
        self.svc.cam.read = read_with_pipe
        x = self.arm.p[0]
        self.arm.p[:3] = [x, 0.0, 0.0]
        self.svc.command("corner", n=1)
        time.sleep(0.3)
        self.arm.p[:3] = [x, -150.0, 80.0]
        self.svc.command("corner", n=2)
        self.assertTrue(fakes.wait_for(lambda: self.svc.snapshot().get("plan") is not None, 5, self.svc))
        self.arm.p[:3] = [x, 0.0, 0.0]

    def tearDown(self):
        self.svc.shutdown()

    def test_pipe_ahead_stops_the_dry_run(self):
        press(self.svc, "dry_run")
        self.assertTrue(fakes.wait_for(lambda: self.svc.snapshot().get("scan") is not None, 5, self.svc))
        time.sleep(1.0)                          # baseline on the clean wall first
        self.pipe = True
        stopped = fakes.wait_for(lambda: self.svc.snapshot().get("scan") is None, 5, self.svc)
        self.assertTrue(stopped, fakes.last_messages(self.svc))
        msg = " ".join(fakes.last_messages(self.svc, 4))
        self.assertIn("выступ", msg)
        self.assertIn("справа", msg)
        self.assertIn("начальный угол", msg)

    def test_accepting_a_step_as_part_of_the_wall(self):
        # robot 2026-11-27: a step at an angle stopped the scan at the 6 cm threshold
        press(self.svc, "dry_run")
        self.assertTrue(fakes.wait_for(lambda: self.svc.snapshot().get("scan") is not None, 5, self.svc))
        time.sleep(1.0)
        self.pipe = True
        self.assertTrue(fakes.wait_for(lambda: self.svc.snapshot().get("scan") is None, 5, self.svc))
        g = self.svc.snapshot()["guard"]
        self.assertEqual(g["offer_cm"], 10)                            # 9 cm step + 2 cm, capped at 10
        self.svc.command("guard_accept")
        self.assertTrue(fakes.wait_for(lambda: self.svc.snapshot()["guard"]["raised"], 3, self.svc))
        self.assertEqual(self.svc.snapshot()["guard"]["cm"], 10.0)
        self.arm.p[:3] = [self.arm.p[0], 0.0, 0.0]
        before = len(self.svc._messages)
        press(self.svc, "dry_run")                                     # the "step" is still there
        done = fakes.wait_for(lambda: self.svc.snapshot().get("scan") is None, 60, self.svc)
        self.assertTrue(done)
        after = [m["text"] for m in list(self.svc._messages)[before:]]
        self.assertFalse(any("остановлен" in m for m in after), after)
        # new corners -> back to 6 cm
        self.svc.command("corners_clear")
        self.assertTrue(fakes.wait_for(lambda: not self.svc.snapshot()["guard"]["raised"], 3, self.svc))

    def test_too_big_to_accept(self):
        self.svc.cam.read = self._wrap(self.svc.cam.read, 98.0)           # 9.8 cm: too close to the 10 cm cap
        press(self.svc, "dry_run")
        self.assertTrue(fakes.wait_for(lambda: self.svc.snapshot().get("scan") is not None, 5, self.svc))
        time.sleep(1.0)
        self.pipe = True
        self.assertTrue(fakes.wait_for(lambda: self.svc.snapshot().get("scan") is None, 5, self.svc))
        self.assertIsNone(self.svc.snapshot()["guard"]["offer_cm"])

    def _wrap(self, read, mm):
        def r(timeout_ms=200):
            f = read(timeout_ms)
            if f is not None and self.pipe:
                f.depth_mm[:, 1100:] = f.depth_mm[400, 640] - mm
            return f
        return r

    def test_clean_wall_dry_run_finishes(self):
        press(self.svc, "dry_run")
        done = fakes.wait_for(lambda: self.svc.snapshot().get("scan") is None, 60, self.svc)
        self.assertTrue(done)
        self.assertFalse(any("выступ" in m or "пропала глубина" in m for m in fakes.last_messages(self.svc, 8)))


if __name__ == "__main__":
    unittest.main()
