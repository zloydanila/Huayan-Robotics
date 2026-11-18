"""Automatic axis calibration on the fake wall (~25 s)."""
import unittest

import fakes


class AutoCalibration(unittest.TestCase):
    def test_finds_axes_and_returns(self):
        svc, arm = fakes.make_service(calibrated=False, start_dist_mm=260)
        try:
            start = arm.p[:3].copy()
            svc.command("auto_calibrate")
            self.assertTrue(fakes.wait_for(lambda: svc.snapshot().get("scan") is not None, 3, svc))
            self.assertTrue(fakes.wait_for(lambda: svc.snapshot().get("scan") is None, 90, svc), "autocal hung")
            c, wx, wy = svc.controller.calibration, svc.wall_cal.x, svc.wall_cal.y
            self.assertIsNotNone(c, fakes.last_messages(svc))
            self.assertEqual((c.axis, c.sign), (0, -1))     # +X shortens the distance
            self.assertEqual((wx.axis, wx.sign), (1, -1))   # camera right = -Y
            self.assertEqual((wy.axis, wy.sign), (2, 1))    # up = +Z
            self.assertLess(float(abs(arm.p[:3] - start).max()), 0.5, "arm did not come back")
        finally:
            svc.shutdown()


if __name__ == "__main__":
    unittest.main()
