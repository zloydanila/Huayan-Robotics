"""Reach check (modules/wall_scan_test/reach_check.py): out of reach, singularity, joint limits --
found before the arm moves; the scan button then asks for a second press (~10 s)."""
import math
import time
import unittest

import fakes
from fakes import S
import reach_check as RC

LIMITS = RC.Limits(q_max=[360, 135, 153, 360, 180, 360], q_min=[-360, -135, -153, -360, -180, -360],
                   v_max=[120] * 6)
FAR_Y = -400.0      # fake arm: no IK solution beyond this along -Y
SING_Y = -250.0     # fake arm: wrist singularity here (J5 swings through 180 deg within a few mm)


def fake_ik(pose, seed=None):
    x, y, z = pose[0], pose[1], pose[2]
    if y < FAR_Y:
        return None
    j5 = 160.0 / math.pi * math.atan((y - SING_Y) / 2.0)        # -80 .. +80, flips within a few mm
    return (y / 10.0, z / 10.0, x / 10.0, 0.0, j5, 0.0)


def line(a, b):
    return [tuple(a) + (0, 0, 0), tuple(b) + (0, 0, 0)]


class Module(unittest.TestCase):
    def run_check(self, wps, dist_axis=None):
        ch = RC.ReachCheck(RC.build_samples(wps, 100.0, dist_axis=dist_axis), LIMITS, fake_ik(wps[0]), fake_ik)
        while not ch.step(10):
            pass
        return ch.result()

    def test_easy_path_is_ok(self):
        r = self.run_check(line((0, 0, 0), (0, -150, 0)))
        self.assertEqual(r["level"], "ok", r)

    def test_out_of_reach_is_an_error(self):
        r = self.run_check(line((0, -350, 0), (0, -450, 0)))
        self.assertEqual(r["level"], "error", r)
        self.assertIn("не дотягивается", r["issues"][0]["text"])

    def test_singularity_on_the_way_is_an_error(self):
        r = self.run_check(line((0, -200, 0), (0, -300, 0)))
        self.assertEqual(r["level"], "error", r)
        self.assertTrue(any("J5" in i["text"] for i in r["issues"]), r)

    def test_joint_limit(self):
        r = self.run_check(line((0, 0, 1300), (0, -50, 1300)))     # J2 = 130 deg: 5 deg from 135
        self.assertEqual(r["level"], "warn", r)
        self.assertIn("J2", r["issues"][0]["text"])

    def test_depth_probe_only_warns(self):
        # distance hold could take the camera 3 cm further along -Y than the capture point
        r = self.run_check([(0, -385, 0, 0, 0, 0)], dist_axis=1)
        self.assertEqual(r["level"], "warn", r)


def kin_arm(arm):
    """Gives a FakeArm the controller kinematics calls."""
    arm.read_kin_frame = lambda: (fake_ik(arm.read_tcp_pose().as_tuple()), (0,) * 6, (0,) * 6)
    arm.inverse_kin = lambda pose, seed, tcp, ucs: fake_ik(pose, seed)
    arm.read_joint_limits = lambda: (LIMITS.q_max, LIMITS.q_min, LIMITS.v_max)
    return arm


class Service(unittest.TestCase):
    def test_bad_area_is_reported_and_scan_needs_a_second_press(self):
        svc, arm = fakes.make_service(calibrated=True)
        kin_arm(arm)
        try:
            x = arm.p[0]

            def mark(y1, y2):
                arm.p[:3] = [x, y1, 0.0]
                svc.command("corner", n=1)
                time.sleep(0.3)
                arm.p[:3] = [x, y2, 60.0]
                svc.command("corner", n=2)
                time.sleep(0.3)
                arm.p[:3] = [x, y1, 0.0]

            def plan_check():
                rc = svc.snapshot().get("reach") or {}
                p = rc.get("plan") or {}
                return p if p.get("level") and not p.get("running") else None

            mark(0.0, -120.0)
            self.assertTrue(fakes.wait_for(plan_check, 10, svc), fakes.last_messages(svc))
            self.assertEqual(plan_check()["level"], "ok", plan_check())
            self.assertTrue(fakes.wait_for(lambda: (svc.snapshot()["reach"] or {}).get("live"), 5, svc))

            mark(-180.0, -320.0)                      # crosses the fake wrist singularity at -250
            self.assertTrue(fakes.wait_for(plan_check, 10, svc), fakes.last_messages(svc))
            self.assertEqual(plan_check()["level"], "error", plan_check())

            svc.heartbeat()
            svc.command("scan")
            time.sleep(0.5)
            snap = svc.snapshot()
            self.assertIsNone(snap.get("scan"), "a scan expected to fault must not start on the first press")
            self.assertTrue(snap["confirm"] and snap["confirm"]["risk"], snap.get("confirm"))
            svc.command("stop")
        finally:
            svc.shutdown()


if __name__ == "__main__":
    unittest.main()
