"""Max area from one robot stand in the service (panel: "Найти максимальную область"):
the map is computed through IK without moving the arm, the corners come from it, and a
map computed elsewhere is refused. Fake arm + camera (tests/fakes.py), ~10 s."""
import time
import unittest

import fakes


class MaxAreaService(unittest.TestCase):
    def setUp(self):
        self.svc, self.arm = fakes.make_service(calibrated=True)
        # wrist singularity to the right of the start pose: right = base -Y, J5 = 10 deg 250 mm right
        self.arm.ik_j5 = lambda pose: 60.0 + 0.2 * pose[1]

    def tearDown(self):
        self.arm.ik_j5 = None
        self.svc.shutdown()

    def area(self):
        return self.svc.snapshot().get("area")

    def compute(self):
        self.svc.command("area_map")
        ok = fakes.wait_for(lambda: (self.area() or {}).get("rows") is not None, 60, self.svc)
        self.assertTrue(ok, fakes.last_messages(self.svc))
        return self.area()

    def test_map_rect_and_apply(self):
        p0 = self.arm.read_tcp_pose().as_tuple()
        a = self.compute()
        self.assertEqual(self.arm.read_tcp_pose().as_tuple()[:3], p0[:3])     # the arm did not move
        rows = a["rows"]
        self.assertEqual(rows[a["cy"]][a["cx"]], "g")                         # the current pose
        self.assertIn("r", "".join(rows))                                     # the singularity is on the map
        r = a["rect"]
        self.assertIsNotNone(r)
        for row in rows[r["top"]:r["bottom"] + 1]:
            self.assertEqual(set(row[r["c0"]:r["c1"] + 1]), {"g"})
        self.assertLessEqual(r["frames"], 60)
        self.assertTrue(any("Максимальная область" in m for m in fakes.last_messages(self.svc, 5)))

        self.svc.command("area_apply")
        self.assertTrue(fakes.wait_for(lambda: self.svc.snapshot().get("plan") is not None, 10, self.svc),
                        fakes.last_messages(self.svc))
        plan = self.svc.snapshot()["plan"]
        self.assertEqual(plan["frames"], r["frames"])
        corners = self.svc.snapshot()["corners"]
        # right edge of the area stays left of the yellow cells (J5 < 20 from 200 mm right: y < -200)
        self.assertGreaterEqual(min(c[1] for c in corners), -200.0 - 1e-6)

    def test_down_right_from_the_top_left_corner(self):
        # after moving the robot right and pointing at the top-right corner of the previous scan
        self.arm.ik_j5 = None
        p0 = self.arm.read_tcp_pose().as_tuple()
        self.svc.command("area_map", sx=1, sy=-1)
        self.assertTrue(fakes.wait_for(lambda: (self.area() or {}).get("rows") is not None, 60, self.svc),
                        fakes.last_messages(self.svc))
        a = self.area()
        self.assertEqual((a["sx"], a["sy"]), (1, -1))
        self.assertEqual((a["cx"], a["cy"]), (0, 0))                      # top-left cell of the map
        self.assertIn("вниз-вправо", " ".join(fakes.last_messages(self.svc, 3)))
        self.svc.command("area_apply")
        self.assertTrue(fakes.wait_for(lambda: self.svc.snapshot().get("plan") is not None, 10, self.svc))
        c1, c2 = self.svc.snapshot()["corners"]
        self.assertAlmostEqual(c1[1], p0[1], delta=1.0)                   # corner 1 = where the camera is
        self.assertAlmostEqual(c1[2], p0[2], delta=1.0)
        self.assertLess(c2[1], c1[1] - 50)                                # right = base -Y
        self.assertLess(c2[2], c1[2] - 50)                                # down = base -Z

    def test_moved_arm_makes_map_stale(self):
        self.compute()
        self.arm.p[2] += 20.0                    # someone jogged the arm after the map
        time.sleep(0.3)
        self.assertTrue(fakes.wait_for(lambda: self.area()["stale"], 3, self.svc))
        self.svc.command("area_apply")
        time.sleep(0.5)
        self.assertTrue(any("сдвинулась" in m for m in fakes.last_messages(self.svc)))
        self.assertIsNone(self.svc.snapshot()["corners"][0])

    def test_needs_calibration(self):
        self.svc.shutdown()
        self.svc, self.arm = fakes.make_service(calibrated=False)
        self.svc.command("area_map")
        time.sleep(0.5)
        self.assertTrue(any("откалибруйте" in m for m in fakes.last_messages(self.svc)))
        self.assertIsNone(self.area())


if __name__ == "__main__":
    unittest.main()
