"""Hand-eye calibration, step 3: robot pose handling in modules/hand_eye/collect.py.

No robot, no camera: Elfin's RX/RY/RZ convention, quaternions, the check against the
controller's own RPY2Quaternion (fake controller), forward kinematics call, solving a run.
"""
import os
import sys
import unittest

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "modules", "hand_eye"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import collect as CL  # noqa: E402
from test_handeye_solve import make_data, X_TRUE  # noqa: E402


def R_to_rpy(R):
    """Inverse of collect.rpy_to_R (R = Rz Ry Rx), degrees -- what the controller would report."""
    ry = np.arcsin(-R[2, 0])
    rx = np.arctan2(R[2, 1], R[2, 2])
    rz = np.arctan2(R[1, 0], R[0, 0])
    return np.degrees([rx, ry, rz])


def quat_fixed_xyz(rx, ry, rz):
    """Textbook quaternion for fixed-axis XYZ (= intrinsic ZYX) Euler angles, (w, x, y, z)."""
    a, b, c = np.radians([rx, ry, rz]) / 2
    return [np.cos(a) * np.cos(b) * np.cos(c) + np.sin(a) * np.sin(b) * np.sin(c),
            np.sin(a) * np.cos(b) * np.cos(c) - np.cos(a) * np.sin(b) * np.sin(c),
            np.cos(a) * np.sin(b) * np.cos(c) + np.sin(a) * np.cos(b) * np.sin(c),
            np.cos(a) * np.cos(b) * np.sin(c) - np.sin(a) * np.sin(b) * np.cos(c)]


class FakeCps:
    """Controller stand-in: RPY2Quaternion with a chosen convention, FK that records its args."""

    def __init__(self, convention="fixed_xyz"):
        self.convention = convention
        self.fk_args = None

    def HRIF_RPY2Quaternion(self, box, rx, ry, rz, result):
        if self.convention == "fixed_xyz":
            q = quat_fixed_xyz(rx, ry, rz)
        else:                                   # intrinsic XYZ = fixed ZYX: R = Rx Ry Rz -- a different convention
            R = CL.rpy_to_R(rx, 0, 0) @ CL.rpy_to_R(0, ry, 0) @ CL.rpy_to_R(0, 0, rz)
            q = CL.R_to_quat(R)
        result.extend(q)
        return 0

    def HRIF_ReadActJointPos(self, box, rbt, result):
        result.extend([0, -30, 90, 0, 60, 0])
        return 0

    def HRIF_GetForwardKin(self, box, rbt, joints, tcp, ucs, result):
        self.fk_args = (list(joints), list(tcp), list(ucs))
        result.extend([500, 0, 400, 180, 0, 90])
        return 0


class PoseMath(unittest.TestCase):
    def test_single_axes(self):
        c, s = np.cos(np.radians(30)), np.sin(np.radians(30))
        np.testing.assert_allclose(CL.rpy_to_R(30, 0, 0), [[1, 0, 0], [0, c, -s], [0, s, c]], atol=1e-12)
        np.testing.assert_allclose(CL.rpy_to_R(0, 30, 0), [[c, 0, s], [0, 1, 0], [-s, 0, c]], atol=1e-12)
        np.testing.assert_allclose(CL.rpy_to_R(0, 0, 30), [[c, -s, 0], [s, c, 0], [0, 0, 1]], atol=1e-12)

    def test_order_is_z_y_x(self):
        R = CL.rpy_to_R(10, 20, 30)
        np.testing.assert_allclose(R, CL.rpy_to_R(0, 0, 30) @ CL.rpy_to_R(0, 20, 0) @ CL.rpy_to_R(10, 0, 0))
        np.testing.assert_allclose(CL.rpy_to_R(*R_to_rpy(R)), R, atol=1e-12)

    def test_pose_to_T(self):
        T = CL.pose_to_T([100, -20, 300, 0, 0, 90])
        np.testing.assert_allclose(T[:3, 3], [100, -20, 300])
        np.testing.assert_allclose(T[:3, :3] @ [1, 0, 0], [0, 1, 0], atol=1e-12)

    def test_quaternion(self):
        np.testing.assert_allclose(CL.R_to_quat(CL.rpy_to_R(0, 0, 90)), [np.sqrt(.5), 0, 0, np.sqrt(.5)], atol=1e-12)
        for rpy in [(10, 20, 30), (179, 5, -170), (0, 180, 0), (180, 0, 0), (-35, 15, 120)]:   # incl. 180 deg cases
            q = CL.R_to_quat(CL.rpy_to_R(*rpy))
            qt = np.array(quat_fixed_xyz(*rpy))
            self.assertAlmostEqual(abs(float(np.dot(q, qt / np.linalg.norm(qt)))), 1.0, places=9, msg=str(rpy))


class Controller(unittest.TestCase):
    def test_convention_matches(self):
        self.assertLess(CL.check_rpy_convention(FakeCps("fixed_xyz")), 1e-6)

    def test_wrong_convention_is_caught(self):
        self.assertGreater(CL.check_rpy_convention(FakeCps("intrinsic_xyz")), 1.0)

    def test_flange_uses_zero_tcp_and_ucs(self):
        cps = FakeCps()
        flange, joints = CL.read_flange(cps)
        self.assertEqual(flange, [500, 0, 400, 180, 0, 90])
        self.assertEqual(cps.fk_args, ([0, -30, 90, 0, 60, 0], [0.0] * 6, [0.0] * 6))


class SolveRun(unittest.TestCase):
    def run_dict(self, n=15, noise_mm=0.0):
        F, C = make_data(n=n, noise_mm=noise_mm, noise_deg=noise_mm / 3)
        poses = [dict(flange=list(F_i[:3, 3]) + list(R_to_rpy(F_i[:3, :3])), T_cam_board=C_i.tolist())
                 for F_i, C_i in zip(F, C)]
        return dict(poses=poses)

    def test_solves_from_controller_style_poses(self):
        X, res, numbers = CL.solve_run(self.run_dict())
        np.testing.assert_allclose(X, X_TRUE, atol=1e-6)
        self.assertEqual(numbers, list(range(1, 16)))

    def test_drop_bad_pose(self):
        run = self.run_dict(noise_mm=0.2)
        T = np.array(run["poses"][4]["T_cam_board"])
        T[0, 3] += 10.0                                  # pose 5 is bad
        run["poses"][4]["T_cam_board"] = T.tolist()
        _, res, numbers = CL.solve_run(run)
        self.assertEqual(numbers[int(np.argmax(res["per_pose_mm"]))], 5)
        X, res2, numbers2 = CL.solve_run(run, drop=[5])
        self.assertNotIn(5, numbers2)
        self.assertLess(res2["max_mm"], res["max_mm"])
        self.assertLess(np.linalg.norm(X[:3, 3] - X_TRUE[:3, 3]), 1.5)


if __name__ == "__main__":
    unittest.main()
