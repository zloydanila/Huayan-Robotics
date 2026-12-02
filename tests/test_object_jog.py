"""Jog over a table (2026-12-02, on the robot: the wall auto-calibration cannot work looking down, and the
camera could not be jogged down to the table to teach it). With the hand-eye the jog knows where the camera
looks: towards what it sees is guarded like towards a wall; with nothing in range it creeps; in an object
process with the table taught, nothing on the flange (camera body, bracket, wrist) comes closer than
JOG_TABLE_GAP_MM to the table, whichever way the camera looks. Real-time on the fake arm (~30 s)."""
import json
import os
import tempfile
import time
import unittest

import numpy as np

import fakes
from fakes import S

from rawshan.calib.collect import pose_to_T
from rawshan.scan.object import table as OT
from rawshan.scan.object.planner import Settings
from rawshan.scan.object.safety import Safety
from rawshan.scan.object.sim import SIM_T_FLANGE_DEPTH

DOWN = (180.0, 0.0, 0.0)          # flange (and camera) looking straight down
SIDEWAYS = (-90.0, 0.0, 0.0)      # camera looking horizontally (along +Y)


class TableCam(fakes.FakeCam):
    """Depth of a flat table (z = 0 in the base) for the camera on the fake arm; like the Ferret, nothing
    nearer than 170 mm nor farther than 335 mm."""

    def read(self, timeout_ms=200):
        f = super().read(timeout_ms)
        T = pose_to_T(self.arm.p.tolist()) @ SIM_T_FLANGE_DEPTH
        z_axis, h = T[:3, 2], T[2, 3]
        d = h / -z_axis[2] if z_axis[2] < -0.2 else 0.0          # along the optical axis to the plane z = 0
        f.depth_mm = np.full((800, 1280), d if 170.0 <= d <= 335.0 else 0.0, np.float32)
        return f


def _service(flange_z, rpy, process="paint"):
    arm = fakes.FakeArm()
    arm.p[:] = [550.0, 0.0, flange_z, *rpy]
    svc = S.RawshanService()
    svc.arm, svc.cam = arm, TableCam(arm)
    svc._status = "ready"
    svc._jog_X = SIM_T_FLANGE_DEPTH
    svc.start()
    svc.command("select_process", process=process)
    time.sleep(0.4)
    return svc, arm


def _cam_height(arm):
    return float((pose_to_T(arm.p.tolist()) @ SIM_T_FLANGE_DEPTH)[2, 3])


class JogOverTable(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="rawshan_jog_")
        self._table_file = OT.TABLE_FILE
        OT.TABLE_FILE = os.path.join(self.tmp, "object_table.json")
        self.svc = None

    def tearDown(self):
        if self.svc is not None:
            self.svc.shutdown()
        OT.TABLE_FILE = self._table_file

    def _teach_table(self):
        with open(OT.TABLE_FILE, "w") as f:
            json.dump(dict(n=[0.0, 0.0, 1.0], d=0.0, center=[550.0, 0.0, 0.0], rms_mm=0.1), f)

    def test_down_to_the_table_from_out_of_range(self):
        """Nothing in range at first (the table 39 cm away): it creeps down, sees the table, stops at 17 cm."""
        self.svc, arm = _service(flange_z=390.0 + 46.0, rpy=DOWN)
        self.assertAlmostEqual(_cam_height(arm), 390.0, delta=1)
        fakes.hold_jog(self.svc, "z-", 2.0, speed=50)
        self.assertLess(_cam_height(arm), 390.0 - 10, "towards the unseen table must creep, not be refused")
        self.assertGreater(_cam_height(arm), 390.0 - 2.0 * S.JOG_BLIND_UNKNOWN_SPEED - 8, "blind: at most 10 mm/s")
        self.assertTrue(any("пусто" in m for m in fakes.last_messages(self.svc, 5)), fakes.last_messages(self.svc, 5))
        fakes.hold_jog(self.svc, "z-", 9.0, speed=50)
        h = _cam_height(arm)
        self.assertGreaterEqual(h, S.JOG_STOP_MM - 3, "went past 17 cm")
        self.assertLessEqual(h, S.JOG_STOP_MM + 10, "stopped far before 17 cm")

    def test_lost_close_up_is_refused(self):
        """It saw the table at 19 cm and now sees nothing: too close, not far -- no further."""
        self.svc, arm = _service(flange_z=190.0 + 46.0, rpy=DOWN)
        time.sleep(0.5)
        arm.p[2] -= 25.0                             # the camera is now 16.5 cm over the table: depth gives nothing
        time.sleep(0.5)
        z = arm.p[2]
        fakes.hold_jog(self.svc, "z-", 1.0, speed=20)
        self.assertAlmostEqual(arm.p[2], z, delta=0.5)
        self.assertTrue(any("отъедьте" in m for m in fakes.last_messages(self.svc, 5)), fakes.last_messages(self.svc, 5))

    def test_camera_body_kept_off_the_taught_table(self):
        """Looking sideways the camera does not see the table at all; the taught table stops the body."""
        self._teach_table()
        self.svc, arm = _service(flange_z=260.0, rpy=SIDEWAYS)
        sf = Safety(OT.load(), SIM_T_FLANGE_DEPTH, Settings())
        gap0, _ = sf.table_gap(pose_to_T(arm.p.tolist()))
        self.assertGreater(gap0, 100.0)
        fakes.hold_jog(self.svc, "z-", 10.0, speed=50)
        gap, what = sf.table_gap(pose_to_T(arm.p.tolist()))
        self.assertGreaterEqual(gap, S.JOG_TABLE_GAP_MM - 3, f"{what} went to {gap:.0f} mm from the table")
        self.assertLessEqual(gap, S.JOG_TABLE_GAP_MM + 10)
        self.assertTrue(any("стол" in m for m in fakes.last_messages(self.svc, 5)), fakes.last_messages(self.svc, 5))
        fakes.hold_jog(self.svc, "z+", 1.0, speed=20)
        self.assertGreater(sf.table_gap(pose_to_T(arm.p.tolist()))[0], gap + 10, "up must still work")

    def test_no_table_guard_outside_object_processes(self):
        """Plastering: a table taught for car parts is not this robot place's business."""
        self._teach_table()
        self.svc, arm = _service(flange_z=170.0, rpy=SIDEWAYS, process="plaster")
        z = arm.p[2]
        fakes.hold_jog(self.svc, "z-", 1.0, speed=20)
        self.assertLess(arm.p[2], z - 10)


if __name__ == "__main__":
    unittest.main()
