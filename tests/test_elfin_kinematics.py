"""The Elfin E10-L kinematics (rawshan/hw/arm/elfin_kinematics.py) and the simulated arm that follows it
(rawshan/station/sim/arm.py with kin set): FK against Huayan's URDF numbers, IK back to the same joints, the
branch nearest the seed, joint limits, singularities -- and a move that runs into one stops the simulated
arm with the controller's error, the next command raising ElfinError as on the robot."""
import math
import time
import unittest

import numpy as np

import fakes  # noqa: F401  (spawn, temp files)
from rawshan.hw.arm import elfin_kinematics as K
from rawshan.hw.arm.elfin_arm import ElfinError
from rawshan.station.sim import arm as A
from rawshan.station.sim.arm import SimArm


class Kinematics(unittest.TestCase):
    def test_zero_pose_is_the_arm_straight_up(self):
        p = K.fk([0, 0, 0, 0, 0, 0])
        np.testing.assert_allclose(p[:3], [0.0, 0.0, 260.0 + 600.0 + 700.0 + 168.0], atol=1e-6)
        np.testing.assert_allclose(p[3:], [0.0, 0.0, 0.0], atol=1e-6)

    def test_elbow_at_90_puts_the_forearm_level(self):
        # the URDF chain: J3 = 90 deg turns the forearm to +X at the shoulder's height + 600 mm
        p = K.fk([0, 0, 90, 0, 0, 0])
        np.testing.assert_allclose(p[:3], [700.0 + 168.0, 0.0, 860.0], atol=1e-6)

    def test_ik_finds_the_joints_back_on_the_branch_of_the_seed(self):
        rng = np.random.default_rng(3)
        n = 0
        while n < 300:
            q = rng.uniform([-170, -130, -150, -170, -170, -170], [170, 130, 150, 170, 170, 170])
            sg = K.singularity(q)
            if sg["wrist"] < 5 or sg["elbow"] < 5 or sg["shoulder"] < 50:
                continue
            n += 1
            sols = K.ik_all(K.fk(q))
            self.assertTrue(any(np.allclose(s, q, atol=1e-4) for s in sols))
            for s in sols:                                   # every solution puts the flange there
                np.testing.assert_allclose(K.fk_T(s), K.fk_T(q), atol=1e-6)
            got = K.ik(K.fk(q), q + rng.normal(0.0, 2.0, 6))
            np.testing.assert_allclose(got, q, atol=1e-4)

    def test_wrist_singularities_preserve_hint_and_tcp(self):
        for angle in (0., 180., -180.):
            q = [26., 11., 95., 47., angle, -39.]
            tcp = [30., -23., 110., 20., -13., 3.]
            solutions = K.ik_all(K.fk(q, tcp), tcp, q4_hint=q[3])
            self.assertTrue(any(abs(x[3] - q[3]) < 1e-7 for x in solutions))
            for x in solutions:
                np.testing.assert_allclose(K.fk_T(x, tcp), K.fk_T(q, tcp), atol=1e-6)

    def test_eight_solutions_in_the_open(self):
        self.assertEqual(len(K.ik_all(K.fk([10, 20, 60, 30, 40, 50]))), 8)

    def test_tcp_is_carried(self):
        tcp = [0.0, 0.0, 200.0, 0.0, 0.0, 0.0]
        q = [10.0, -20.0, 70.0, 5.0, 50.0, 30.0]
        got = K.ik(K.fk(q, tcp), q, tcp)
        np.testing.assert_allclose(got, q, atol=1e-4)

    def test_out_of_reach_has_no_solution(self):
        self.assertEqual(K.ik_all([1600.0, 0.0, 260.0, 0.0, 90.0, 0.0]), [])
        self.assertIsNone(K.ik([1600.0, 0.0, 260.0, 0.0, 90.0, 0.0], [0] * 6))

    def test_joint_limits_refuse(self):
        q = [0.0, 0.0, 158.0, 0.0, 30.0, 0.0]               # J3 past 153
        pose = K.fk(q)
        wide = ((-1e9,) * 6, (1e9,) * 6)
        self.assertIsNotNone(K.ik(pose, q, limits=wide))
        got = K.ik(pose, q)                                  # with the limits: only branches inside them
        self.assertTrue(got is None or K.within_limits(got))

    def test_nearest_turn_of_a_360_joint(self):
        q = [0.0, 10.0, 90.0, 0.0, 40.0, -350.0]           # J6 can stand at -350 (limits +-360)
        got = K.ik(K.fk(q), q)
        self.assertAlmostEqual(got[5], -350.0, places=4)

    def test_singularity_distances(self):
        sg = K.singularity([0, 0, 0, 0, 0, 0])
        self.assertAlmostEqual(sg["wrist"], 0.0)
        self.assertAlmostEqual(sg["elbow"], 0.0)
        self.assertAlmostEqual(sg["shoulder"], 0.0, places=6)
        sg = K.singularity([0, 0, 90, 0, -40, 0])
        self.assertAlmostEqual(sg["wrist"], 40.0)
        self.assertAlmostEqual(sg["elbow"], 90.0)
        self.assertAlmostEqual(sg["shoulder"], 700.0, places=6)


def _arm(q):
    arm = SimArm(start_pose=K.fk(q))
    arm.use_kinematics(K, seed=q)
    np.testing.assert_allclose(arm.read_joint_pose(), q, atol=1e-4)
    return arm


def _run(arm, timeout=20.0):
    t0 = time.monotonic()
    while (arm.target is not None or arm.queue) and arm.fault is None and time.monotonic() - t0 < timeout:
        arm.physics()
        time.sleep(0.002)


class ArmWithKinematics(unittest.TestCase):
    def test_a_clean_move_follows_the_joints(self):
        q0 = [0.0, 0.0, 100.0, 0.0, 50.0, 0.0]
        arm = _arm(q0)
        p = list(arm.read_tcp_pose())
        p[1] += 100.0
        arm.move_to_pose(p, speed_mm_s=400.0)
        _run(arm)
        self.assertIsNone(arm.fault)
        np.testing.assert_allclose(K.fk(arm.read_joint_pose())[:3], p[:3], atol=1e-3)
        self.assertFalse(arm.read_state().error)

    def test_inverse_kin_is_the_arms_own(self):
        q0 = [0.0, 0.0, 100.0, 0.0, 50.0, 0.0]
        arm = _arm(q0)
        p = K.fk([5.0, 3.0, 95.0, 2.0, 45.0, 1.0])
        np.testing.assert_allclose(arm.inverse_kin(p, q0), [5.0, 3.0, 95.0, 2.0, 45.0, 1.0], atol=1e-4)
        self.assertIsNone(arm.inverse_kin([1700.0, 0.0, 300.0, 0.0, 90.0, 0.0], q0))
        self.assertEqual(arm.read_joint_limits(), (K.JOINT_MIN, K.JOINT_MAX))

    def test_moveL_through_the_wrist_singularity_stops_with_49503(self):
        # the same place, the flange tilted from J5 = +20 to J5 = -20: on one J4 branch the line crosses J5 = 0
        a, b = [0.0, 0.0, 90.0, 0.0, 20.0, 0.0], [0.0, 0.0, 90.0, 0.0, -20.0, 0.0]
        arm = _arm(a)
        arm.move_to_pose(K.fk(b), speed_mm_s=100.0)
        _run(arm)
        self.assertIsNotNone(arm.fault)
        self.assertEqual(arm.fault[0], A.SINGULAR)
        self.assertTrue(arm.read_state().error)
        self.assertEqual(arm.read_state().error_code, A.SINGULAR)
        self.assertTrue(arm.is_motion_done())               # stopped
        with self.assertRaises(ElfinError):                 # the next command: refused, as by the controller
            arm.set_speed_along_axis(0, 10.0)
        with self.assertRaises(ElfinError):
            arm.move_to_pose(K.fk(a))
        self.assertNotEqual(arm.queue_line(K.fk(a), None, 50.0, 50.0, 0.0, 1), 0)

    def test_moveL_into_a_joint_limit_stops(self):
        # J1 at 350 (limit 360): the target is J1 = 10 = -350 -- reachable, but the line there turns J1 past 360
        a = [350.0, 0.0, 90.0, 0.0, 50.0, 0.0]
        arm = _arm(a)
        arm.move_to_pose(K.fk([10.0, 0.0, 90.0, 0.0, 50.0, 0.0]), speed_mm_s=200.0)
        _run(arm)
        self.assertIsNotNone(arm.fault)
        self.assertEqual(arm.fault[0], A.SIM_JOINT_LIMIT)
        self.assertIn("J1", arm.fault[1])
        self.assertLessEqual(arm.read_joint_pose()[0], 360.0)

    def test_a_target_past_the_limits_is_refused(self):
        arm = _arm([0.0, 0.0, 140.0, 0.0, 30.0, 0.0])
        with self.assertRaises(ElfinError):                  # J3 = 160 and no other branch gets there
            arm.move_to_pose(K.fk([0.0, 0.0, 160.0, 0.0, 30.0, 0.0]), speed_mm_s=200.0)

    def test_a_target_out_of_reach_is_refused_at_once(self):
        arm = _arm([0.0, 0.0, 100.0, 0.0, 50.0, 0.0])
        with self.assertRaises(ElfinError):
            arm.move_to_pose([1700.0, 0.0, 300.0, 0.0, 90.0, 0.0])
        self.assertIsNone(arm.fault)                         # a refused command does not fault the arm
        self.assertEqual(arm.queue_line([1700.0, 0.0, 300.0, 0.0, 90.0, 0.0], None, 50, 50, 0, 1),
                         A.IK_UNREACHABLE)

    def test_speedL_out_of_reach_stops_at_the_edge(self):
        arm = _arm([0.0, 0.0, 30.0, 0.0, 50.0, 0.0])
        t0 = time.monotonic()
        while arm.fault is None and time.monotonic() - t0 < 10:
            arm.set_speed_along_axis(0, 250.0, runtime_s=0.5)
            arm.physics()
            time.sleep(0.005)
        self.assertIsNotNone(arm.fault)
        self.assertIn(arm.fault[0], (A.SINGULAR, A.IK_UNREACHABLE))     # straight arm: the elbow singularity
        self.assertLess(float(np.linalg.norm(K.joint_frames(arm.read_joint_pose())[4][:3, 3] -
                                             np.array([0.0, 0.0, 260.0]))), 1300.0 + 1e-6)

    def test_moveJ_goes_in_joints_and_checks_limits(self):
        arm = _arm([0.0, 0.0, 100.0, 0.0, 50.0, 0.0])
        q1 = [20.0, -10.0, 90.0, 10.0, 40.0, 5.0]
        arm.move_joints(q1, speed_deg_s=90.0)
        arm.wait_until_ready(10)
        np.testing.assert_allclose(arm.read_joint_pose(), q1, atol=1e-6)
        np.testing.assert_allclose(arm.read_tcp_pose(), K.fk(q1), atol=1e-6)
        with self.assertRaises(ElfinError):
            arm.move_joints([0.0, 140.0, 90.0, 0.0, 40.0, 0.0])

    def test_servo_points_are_joints(self):
        arm = _arm([0.0, 0.0, 100.0, 0.0, 50.0, 0.0])
        arm.servo_start(0.004, 0.1)
        arm.servo_push([[0.0, 0.0, 100.0, 0.0, 50.0 + 0.01 * k, 0.0] for k in range(50)])
        t0 = time.monotonic()
        while not arm.is_motion_done() and time.monotonic() - t0 < 3:
            time.sleep(0.01)
        arm.physics()
        np.testing.assert_allclose(arm.read_joint_pose()[4], 50.49, atol=1e-6)
        with self.assertRaises(ElfinError):
            arm.servo_push([[0.0, 0.0, 170.0, 0.0, 50.0, 0.0]])

    def test_the_fake_arm_of_the_tests_keeps_its_fake_joints(self):
        arm = SimArm()
        self.assertIsNone(arm.kin)
        self.assertEqual(arm.read_joint_pose()[4], 60.0)


class Station(unittest.TestCase):
    def test_simulated_stations_start_on_the_real_kinematics(self):
        from rawshan.station import sim as SIM
        for scene in ("wall", "box", "hood", "panel"):
            arm, cam, _ = SIM.make_hardware(scene)
            self.assertIs(arm.kin, K)
            q = arm.read_joint_pose()
            self.assertTrue(K.within_limits(q), (scene, q))
            sg = K.singularity(q)
            self.assertGreater(sg["wrist"], 10.0, scene)
            self.assertGreater(sg["elbow"], 10.0, scene)
            np.testing.assert_allclose(K.fk(q)[:3], arm.read_tcp_pose()[:3], atol=1e-6)


if __name__ == "__main__":
    unittest.main()
