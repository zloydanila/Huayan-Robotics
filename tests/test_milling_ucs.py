"""Milling, UCS math (rawshan/processes/milling/ucs.py): 3 points -> frame, base <-> UCS, angles (no robot)."""
import unittest

import numpy as np

from rawshan.processes.milling import ucs as U


class Ucs(unittest.TestCase):
    def test_rot_rpy_round_trip(self):
        for a in [(0, 0, 0), (10, -20, 30), (180, 0, 90), (-170, 45, -120), (5, 89, 7)]:
            r = U.rot(*a)
            self.assertTrue(np.allclose(U.rot(*U.rpy(r)), r, atol=1e-9), a)

    def test_flat_table_square_to_base(self):
        # part corner at (500, -200, 100), edge along base +X, flat table: UCS = base shifted
        u = U.from_3_points((500, -200, 100), (700, -200, 100), (520, -50, 100))
        self.assertTrue(np.allclose(u[:3], (500, -200, 100)))
        self.assertTrue(np.allclose(U.rot(*u[3:]), np.eye(3), atol=1e-9))
        self.assertTrue(np.allclose(U.to_ucs(u, (510, -190, 105)), (10, 10, 5)))

    def test_turned_and_tilted_part(self):
        r = U.rot(8, -5, 30)                                   # tilted 8 / 5 deg, turned 30 deg
        o = np.array([400.0, 150.0, 80.0])
        pts = [o, o + r @ [250, 0, 0], o + r @ [40, 180, 0]]
        u = U.from_3_points(*pts)
        self.assertLess(U.axis_angle_deg(u, [*o, 8, -5, 30]), 1e-6)
        p = U.from_ucs(u, (100, 50, -2))
        self.assertTrue(np.allclose(p, o + r @ [100, 50, -2]))
        self.assertTrue(np.allclose(U.to_ucs(u, p), (100, 50, -2)))

    def test_face_tool(self):
        # taken "the wrong way": X along -X base, point 3 on +Y -> Z points down into the table
        u = U.from_3_points((0, 0, 0), (-100, 0, 0), (-10, 60, 0))
        self.assertLess(U.rot(*u[3:])[2, 2], -0.99)
        down = (0, 0, -1)                                       # the tool points down
        f, flipped = U.face_tool(u, down)
        self.assertTrue(flipped)
        r = U.rot(*f[3:])
        self.assertTrue(np.allclose(r[:, 2], (0, 0, 1), atol=1e-9))          # Z up, out of the part
        self.assertTrue(np.allclose(r[:, 0], U.rot(*u[3:])[:, 0], atol=1e-9))  # X still along 1 -> 2
        self.assertAlmostEqual(U.to_ucs(f, (-10, 60, 0))[1], -60)            # point 3 now on -Y
        same, flipped = U.face_tool(f, down)
        self.assertFalse(flipped)
        self.assertEqual(same, f)

    def test_bad_points(self):
        with self.assertRaises(U.UcsError):
            U.from_3_points((0, 0, 0), (10, 0, 0), (0, 100, 0))      # 1-2 too close
        with self.assertRaises(U.UcsError):
            U.from_3_points((0, 0, 0), (200, 0, 0), (100, 5, 0))     # 3 almost on the line


if __name__ == "__main__":
    unittest.main()
