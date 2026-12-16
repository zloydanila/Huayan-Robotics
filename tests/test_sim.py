"""The station simulation (rawshan/station/sim): the simulated arm's valve switching and wrist turn, the
rendered camera, the switch that keeps it apart from the robot, and the station on it -- connect, automatic
axis calibration and a wall scan whose heightmap finds the wall's unevenness, the table of the paint process
(~2 min; a whole paint cycle: experiments/sim/run_cycle.py paint)."""
import concurrent.futures
import os
import shutil
import tempfile
import time
import unittest
from unittest.mock import patch

import numpy as np

import fakes
from fakes import S
from rawshan.station import sim as SIM
from rawshan.station.sim.arm import SimArm
from rawshan.station.sim.camera import SimCamera
from rawshan.station.sim.world import WALL_X_MM, make_scene, wall_relief


def _wall_hw():
    arm, cam, ql = SIM.make_hardware("wall")
    return arm, cam, ql


class Arm(unittest.TestCase):
    @patch("rawshan.station.sim.arm.time")
    def test_armed_output_switches_that_far_before_the_end_of_the_move(self, clock):
        # A scheduler pause of 15 ms at 400 mm/s consumes the entire 6 mm tolerance.
        # Advance only this simulated arm, in the intended 2 ms increments.
        clock.monotonic.return_value = 0.0
        arm = SimArm()
        arm.move_to_pose([200.0, 0.0, 0.0, 0.0, 0.0, 0.0], speed_mm_s=400.0)
        arm.box_do_before_target(1, True, 50.0)
        self.assertFalse(arm.read_box_do(1))
        for tick in range(1, 501):
            clock.monotonic.return_value = tick * 0.002
            arm.physics()
            if arm.target is None:
                break
        self.assertIsNone(arm.target)
        fired = [e for e in arm.io_log if e[1] == "fired"]
        self.assertEqual(len(fired), 1)
        self.assertTrue(arm.read_box_do(1))
        self.assertAlmostEqual(fired[0][4][0], 150.0, delta=6.0)      # 50 mm before x = 200 (+ one tick)

    def test_armed_output_on_a_standing_arm_switches_at_once_and_stop_drops_armed(self):
        arm = SimArm()
        arm.box_do_before_target(2, True, 30.0)
        self.assertTrue(arm.read_box_do(2))
        arm.move_to_pose([300.0, 0.0, 0.0, 0.0, 0.0, 0.0], speed_mm_s=50.0)
        arm.box_do_before_target(2, False, 30.0)
        arm.stop()
        time.sleep(0.05)
        arm.physics()
        self.assertTrue(arm.read_box_do(2))                            # the armed close went with the STOP

    def test_wrist_turns_along_the_move(self):
        arm = SimArm()
        arm.move_to_pose([100.0, 0.0, 0.0, 0.0, 0.0, 40.0], speed_mm_s=200.0)
        time.sleep(0.25)
        mid = arm.read_tcp_pose().as_tuple()
        self.assertGreater(mid[0], 20.0)
        self.assertLess(mid[0], 90.0)
        self.assertAlmostEqual(mid[5] / 40.0, mid[0] / 100.0, delta=0.08)   # turned as far as it went
        arm.wait_until_ready(5)
        self.assertAlmostEqual(arm.read_tcp_pose()[5], 40.0, places=6)

    def test_queue_runs_in_order_and_reports_the_running_command(self):
        arm = SimArm()
        for k, x in enumerate((50.0, 100.0, 150.0)):
            self.assertEqual(arm.queue_line([x, 0, 0, 0, 0, 0], None, 500.0, 500.0, 0.0, k), 0)
        seen = set()
        t0 = time.monotonic()
        while not arm.is_motion_done() and time.monotonic() - t0 < 5:
            seen.add(arm.current_cmd_id())
            time.sleep(0.005)
        self.assertEqual(seen - {-1}, {0, 1, 2})
        self.assertAlmostEqual(arm.p[0], 150.0)


class Camera(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arm, cls.cam, _ = _wall_hw()

    def test_sees_the_wall_at_the_start_distance_and_its_relief(self):
        f = self.cam.read()
        self.assertEqual(f.depth_mm.shape, (800, 1280))
        self.assertGreater(float((f.depth_mm > 0).mean()), 0.95)
        T = self.cam.camera_T()
        c = T[:3, 3]
        self.assertAlmostEqual(float(np.median(f.depth_mm[390:410, 630:650])),
                               WALL_X_MM - wall_relief(c[1], c[2]) - c[0], delta=1.0)

    def test_nearer_than_17_cm_is_not_seen(self):
        p = list(self.arm.read_tcp_pose())
        try:
            self.arm.p[0] += 120.0                                       # 26 -> 14 cm from the wall
            self.cam._cache = None
            self.assertLess(float((self.cam.read().depth_mm > 0).mean()), 0.01)
        finally:
            self.arm.p[:] = p

    def test_the_picture_slides_with_the_arm(self):
        import cv2
        a = self.cam.read().color_bgr[:, :, 0].astype(np.float32)
        p = list(self.arm.read_tcp_pose())
        try:
            self.arm.p[1] -= 10.0                                        # 10 mm to the camera's right (-Y)
            b = self.cam.read().color_bgr[:, :, 0].astype(np.float32)
        finally:
            self.arm.p[:] = p
        (dx, dy), _ = cv2.phaseCorrelate(a, b)
        self.assertAlmostEqual(abs(dx), 10.0 * 956.29 / 260.0, delta=6.0)   # ~37 px at 26 cm
        self.assertLess(abs(dy), 3.0)

    def test_object_scene_sees_the_part_on_the_table(self):
        scene = make_scene("box")
        arm = SimArm(start_pose=SIM.start_pose(scene, self.cam.X))
        d = SimCamera(arm, scene, self.cam.X).read().depth_mm
        self.assertAlmostEqual(float(np.median(d[d > 0])), 260.0, delta=15.0)    # the box top, from above


class Switch(unittest.TestCase):
    def test_simulation_only_with_its_own_folders(self):
        from rawshan.core import paths
        if not paths.SIM:
            with self.assertRaises(RuntimeError):
                S.RawshanService(sim="wall")

    def test_sim_folders(self):
        import subprocess
        import sys
        code = ("from rawshan.core import paths as p; import os; "
                "print(p.DATA_DIR); print(p.CALIB_DIR); print(os.path.isfile(p.calib_file('hand_eye.json')))")
        env = dict(os.environ, RAWSHAN_SIM="wall", PYTHONPATH=fakes.REPO)
        out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, env=env, cwd=fakes.REPO,
                             timeout=60).stdout.split()
        self.assertEqual(out[0], os.path.join(fakes.REPO, "data", "sim"))
        self.assertEqual(out[1], os.path.join(fakes.REPO, "data", "sim", "calib"))
        self.assertEqual(out[2], "True")                                  # the hand-eye copied in

    def test_server_knows_the_scenes(self):
        import ast
        with open(os.path.join(fakes.REPO, "apps", "web", "server.py"), encoding="utf-8") as f:
            tree = ast.parse(f.read())
        scenes = next(ast.literal_eval(n.value) for n in tree.body
                      if isinstance(n, ast.Assign) and getattr(n.targets[0], "id", "") == "SIM_SCENES")
        self.assertEqual(tuple(scenes), SIM.SCENES)


class WallStation(unittest.TestCase):
    """The station on the simulated wall: connect, auto-calibration, a 2 x 2 scan, the bulge on the map."""

    def test_connect_calibrate_scan(self):
        svc = S.RawshanService(sim="wall", sim_any_dirs=True)
        svc.start()
        run_dir = None
        try:
            svc.command("connect")
            self.assertTrue(fakes.wait_for(lambda: svc.snapshot()["status"] == "ready", 60, svc),
                            fakes.last_messages(svc))
            self.assertEqual(svc.snapshot()["sim"], "wall")
            arm = svc.arm
            svc.command("auto_calibrate")
            self.assertTrue(fakes.wait_for(lambda: svc.snapshot().get("scan") is not None, 3, svc))
            self.assertTrue(fakes.wait_for(lambda: svc.snapshot().get("scan") is None, 90, svc), "autocal hung")
            c, wx, wy = svc.controller.calibration, svc.wall_cal.x, svc.wall_cal.y
            self.assertEqual((c.axis, c.sign), (0, -1), fakes.last_messages(svc))   # +X = towards the wall
            self.assertEqual((wx.axis, wx.sign), (1, -1))                            # right = -Y
            self.assertEqual((wy.axis, wy.sign), (2, 1))                             # up = +Z
            home = arm.p.copy()
            svc.command("corner", n=1)
            time.sleep(0.3)
            arm.p[:3] = home[:3] + [0.0, -120.0, 80.0]
            svc.command("corner", n=2)
            self.assertTrue(fakes.wait_for(lambda: svc.snapshot().get("plan") is not None, 10, svc),
                            fakes.last_messages(svc))
            arm.p[:] = home
            svc.heartbeat()
            svc.command("scan")
            time.sleep(0.5)
            if svc.snapshot().get("confirm"):
                svc.command("scan")
            self.assertTrue(fakes.wait_for(lambda: svc.snapshot().get("result") is not None, 400, svc),
                            fakes.last_messages(svc))
            r = svc.snapshot()["result"]
            self.assertNotIn("error", r)
            run_dir = os.path.join(S.RUNS_DIR, r["run"])
            for f in ("stitched.ply", "heightmap.png", "heightmap.npz", "result.json"):
                self.assertTrue(os.path.isfile(os.path.join(run_dir, f)), f)
            self.assertGreater(r["std_mm"], 0.3, "the simulated wall is not flat: the map must show it")
        finally:
            svc.shutdown()
            if run_dir:
                shutil.rmtree(run_dir, ignore_errors=True)


class PaintStation(unittest.TestCase):
    """The paint process on the simulated box: «Запомнить стол» from the rendered picture (the whole paint
    cycle -- part scan, plan, check, runs -- takes minutes: experiments/sim/run_cycle.py paint)."""

    def setUp(self):
        from rawshan.processes.paint import process as PP
        from rawshan.scan.object import store
        from rawshan.scan.object import table as OT
        self.tmp = tempfile.mkdtemp(prefix="rawshan_sim_paint_")
        self._old = (store.OBJECTS_DIR, OT.TABLE_FILE, PP.store_file)
        store.OBJECTS_DIR = os.path.join(self.tmp, "objects")
        OT.TABLE_FILE = os.path.join(self.tmp, "object_table.json")
        PP.store_file = lambda: os.path.join(self.tmp, "paint.json")
        self.svc = S.RawshanService(sim="box", sim_any_dirs=True)
        self.svc.start()
        self.svc.command("connect")
        self.assertTrue(fakes.wait_for(lambda: self.svc.snapshot()["status"] == "ready", 60, self.svc))
        self.svc.command("select_process", process="paint")

    def tearDown(self):
        from rawshan.processes.paint import process as PP
        from rawshan.scan.object import store
        from rawshan.scan.object import table as OT
        self.svc.shutdown()
        store.OBJECTS_DIR, OT.TABLE_FILE, PP.store_file = self._old
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_table_is_taught_from_the_picture(self):
        from rawshan.scan.object import table as OT
        from rawshan.scan.object.geometry import flange_pose_for, look_at
        arm = self.svc.arm
        arm.p[:] = flange_pose_for(look_at(np.array([550.0, 300.0, 260.0]), np.array([550.0, 300.0, 0.0])),
                                   self.svc.cam.X)
        self.svc.command("object_table")
        self.assertTrue(fakes.wait_for(lambda: "Стол запомнен" in " ".join(fakes.last_messages(self.svc, 3)), 60,
                                       self.svc), fakes.last_messages(self.svc))
        tb = OT.load()
        self.assertGreater(tb["n"][2], 0.999)                       # the table top is level...
        self.assertAlmostEqual(OT.height(tb, np.array([[550.0, 300.0, 0.0]]))[0], 0.0, delta=1.0)   # ...at z = 0


if __name__ == "__main__":
    unittest.main()
