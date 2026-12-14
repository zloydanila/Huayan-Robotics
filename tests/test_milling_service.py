"""Milling on the station (fake arm + camera): UCS from three points, program zero, tool length, and
«Проверить» -- the program through the (fake) inverse kinematics from the control loop (~10 s)."""
import os
import tempfile
import time
import unittest

import numpy as np

import fakes
from rawshan.core import paths
from rawshan.processes.milling import process as MP
from rawshan.processes.milling import programs as P

SQUARE = "G21 G90\nG0 Z5\nG0 X0 Y0\nG1 Z-1 F600\nG1 X50\nY30\nX0\nY0\nG0 Z5\nM30\n"
SPINDLE = "G21 G90\nG0 Z5\nM3 S12000\nG0 X0 Y0\nG1 Z-1 F1200\nG1 X20\nG0 Z5\nM5\nM30\n"
ARCS = "G21 G90\nG0 Z5\nG0 X10 Y0\nG1 Z-1 F1800\nG2 X10 Y0 I10 J0\nG1 X30\nG3 X50 Y0 I10 J0\nG0 Z5\nM30\n"


class MillingOnStation(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.mkdtemp()
        self._old = paths.MILLING_DIR, MP.store_file
        paths.MILLING_DIR = os.path.join(tmp, "milling")          # never the robot's own data / calib
        MP.store_file = lambda: os.path.join(tmp, "milling.json")
        self.svc, self.arm = fakes.make_service(calibrated=True)
        self.run_cmd("select_process", process="milling")
        P.save("sq.nc", SQUARE)

    def tearDown(self):
        self.svc.shutdown()
        paths.MILLING_DIR, MP.store_file = self._old

    def run_cmd(self, _cmd, **kw):
        # Wait for the worker to process the command AND publish its next snapshot before moving
        # the simulated arm to the next contact. A fixed sleep could record two touches at one pose.
        seen = []
        self.svc._cmd_test_barrier = lambda: seen.append(self.svc._snapshot)
        self.svc.command(_cmd, **kw)
        self.svc.command("test_barrier")
        self.assertTrue(fakes.wait_for(lambda: seen and self.svc._snapshot is not seen[0], 3, self.svc, step=0.02),
                        f"Нет снимка после {_cmd}")

    def msgs(self, n=4):
        return " | ".join(fakes.last_messages(self.svc, n))

    def mill(self):
        return self.svc.snapshot()["milling"]

    def touch(self, n, xyz):
        self.arm.p[:3] = xyz
        self.arm.p[3:] = (180.0, 0, 0)                          # flange Z down, like on the robot
        self.run_cmd("mill_ucs_point", n=n)

    def teach(self, origin_x=50.0):
        self.touch(1, (origin_x, 0, 0))
        self.touch(2, (origin_x + 100, 0, 0))
        self.touch(3, (origin_x, 100, 0))
        self.run_cmd("mill_ucs_compute")

    def test_ucs_zero_save_load(self):
        self.teach()
        m = self.mill()
        self.assertIn("UCS установлен", self.msgs())
        self.assertAlmostEqual(m["ucs_points"][1][0], 100.0, places=3)
        self.arm.p[:3] = (60, 20, 5)
        time.sleep(0.3)
        self.assertEqual([round(v) for v in self.mill()["live"]["ucs"]], [10, 20, 5])
        self.run_cmd("mill_zero_here")
        self.assertEqual([round(v) for v in self.mill()["zero"]], [10, 20, 5])
        self.run_cmd("mill_ucs_save", ucs="стол 1")
        self.run_cmd("mill_zero_reset")
        self.run_cmd("mill_ucs_load", ucs="стол 1")
        m = self.mill()
        self.assertEqual(m["ucs_name"], "стол 1")
        self.assertEqual([round(v) for v in m["zero"]], [10, 20, 5])
        self.assertEqual([s["name"] for s in m["saved"]], ["стол 1"])

    def test_ucs_z_faces_the_tool(self):
        self.arm.p[3:] = (180.0, 0, 0)                          # flange Z pointing down, at all three points
        for n, xyz in ((1, (50, 0, 0)), (2, (-50, 0, 0)), (3, (40, 60, 0))):   # 1 -> 2 along -X, 3 on +Y: Z down
            self.arm.p[:3] = xyz
            self.run_cmd("mill_ucs_point", n=n)
        self.run_cmd("mill_ucs_compute")
        from rawshan.processes.milling import ucs as U
        self.assertGreater(U.rot(*self.mill()["ucs"][3:])[2, 2], 0.99)       # Z up anyway
        self.assertIn("ось Y развёрнута", self.msgs())

    def test_tool_length_moves_the_tip(self):
        self.run_cmd("mill_tool", length=100)
        self.arm.p[:3] = (50, 0, 0)
        self.arm.p[3:] = (180.0, 0, 0)          # flange Z pointing down
        self.run_cmd("mill_ucs_point", n=1)
        self.assertAlmostEqual(self.mill()["points"][0][2], -100.0, places=3)

    def test_check_green_then_red(self):
        self.teach()
        self.run_cmd("mill_program", program="sq.nc")
        self.run_cmd("mill_check")
        self.assertTrue(fakes.wait_for(lambda: self.mill()["check"] is not None, 20, self.svc), self.msgs())
        c = self.mill()["check"]
        self.assertEqual(c["worst"], "ok", c["issues"])
        self.assertIn("все точки в порядке", self.msgs())
        # far out: the square's X50 leaves the fake arm's 1500 mm reach
        self.teach(origin_x=1470.0)
        self.assertIsNone(self.mill()["check"])                         # a new UCS drops the old result
        self.run_cmd("mill_check")
        self.assertTrue(fakes.wait_for(lambda: self.mill()["check"] is not None, 20, self.svc), self.msgs())
        c = self.mill()["check"]
        self.assertEqual(c["worst"], "bad")
        self.assertTrue(any(mk[3] == "bad" for mk in c["marks"]))
        self.assertIn("запускать нельзя", self.msgs(8))

    def test_calibrated_tcp_is_used(self):
        import json
        with open(MP.store_file(), "w", encoding="utf-8") as f:     # what tcp_try.py writes
            json.dump({"tcp_mm": [5.0, 0.0, 100.0], "tcp_at": "2026-12-02 18:30", "tcp_rms_mm": 0.3}, f)
        self.svc.process.__init__(self.svc)                            # the process reads it on start
        self.arm.p[:3] = (50, 0, 0)
        self.arm.p[3:] = (180.0, 0, 0)                                 # flange down: its X stays, Z flips
        self.run_cmd("mill_ucs_point", n=1)
        self.assertEqual([round(v, 3) for v in self.mill()["points"][0]], [55.0, 0.0, -100.0])
        self.assertEqual(self.mill()["tcp_at"], "2026-12-02 18:30")
        self.run_cmd("mill_tool", length=80)                           # typing a length replaces the calibration
        self.assertEqual(self.mill()["tcp_mm"], [0.0, 0.0, 80.0])
        self.assertIsNone(self.mill()["tcp_at"])

    def checked(self, program):
        P.save(program, {"sq.nc": SQUARE, "arc.nc": ARCS}.get(program, SPINDLE))
        self.teach()
        self.run_cmd("mill_program", program=program)
        self.run_cmd("mill_check")
        self.assertTrue(fakes.wait_for(lambda: self.mill()["check"] is not None, 20, self.svc), self.msgs())
        self.arm.p[:3] = (60, 10, 30)                    # above the part (UCS Z up = base Z up here)
        self.arm.p[3:] = (180.0, 0, 0)

    def wait_run_done(self, timeout=40):
        return fakes.wait_for(lambda: self.mill()["run"] is None, timeout, self.svc)

    def test_air_run_follows_the_program_lifted(self):
        self.checked("sq.nc")
        self.run_cmd("mill_run", lift=10)
        self.assertIsNotNone(self.mill()["run"], self.msgs())
        lowest = [1e9]

        def low():
            lowest[0] = min(lowest[0], float(self.arm.p[2]))
            return self.mill()["run"] is None
        self.assertTrue(fakes.wait_for(low, 60, self.svc, step=0.05), self.msgs())
        self.assertIn("Прогон в воздухе завершён", self.msgs(6))
        # the program's deepest point Z-1 at +10 mm: tip at 9 mm above the UCS origin (flange = tip, TCP 0)
        self.assertGreater(lowest[0], 8.0)
        self.assertLess(lowest[0], 10.5)
        self.assertEqual([round(v) for v in self.arm.p[:3]], [50, 0, 15])   # G0 Z5 at X0 Y0 (+10) ... last point

    def test_spindle_prompt_pause_and_continue(self):
        self.checked("sp.nc")
        self.run_cmd("mill_run", lift=0)
        self.assertTrue(fakes.wait_for(lambda: (self.mill()["run"] or {}).get("paused"), 30, self.svc), self.msgs())
        self.assertIn("включите шпиндель", self.mill()["run"]["prompt"])
        self.run_cmd("mill_continue")
        self.run_cmd("mill_pause")
        self.assertTrue(self.mill()["run"]["paused"])
        self.run_cmd("mill_continue")
        self.assertTrue(self.wait_run_done(), self.msgs())
        self.assertIn("Программа выполнена", self.msgs(6))

    def test_cannot_move_while_waiting_for_spindle_and_continue(self):
        self.checked("sp.nc")
        self.run_cmd("mill_run", lift=0)
        self.assertTrue(fakes.wait_for(lambda: (self.mill()["run"] or {}).get("paused"), 30, self.svc))
        sent = len(self.arm.queued)
        self.arm.p[0] += 2
        self.run_cmd("mill_continue")
        self.assertIsNone(self.mill()["run"])
        self.assertIsNone(self.mill()["check"])
        self.assertEqual(len(self.arm.queued), sent)
        self.assertIn("не подтверждён", self.msgs())

    def test_arcs_go_as_movec_in_one_queue(self):
        self.checked("arc.nc")
        self.run_cmd("mill_run", lift=10)
        self.assertTrue(self.wait_run_done(60), self.msgs())
        self.assertIn("Прогон в воздухе завершён", self.msgs(6))
        kinds = [k for k, _cid, _r in self.arm.queued]
        self.assertGreaterEqual(kinds.count("C"), 4)                 # full circle (3 pieces) + half circle (2)
        ids = [cid for _k, cid, _r in self.arm.queued]
        self.assertEqual(ids, list(range(1, len(ids) + 1)))          # every command once, in order
        self.assertEqual(self.arm.queued[-1][2], 0.0)                # the last one stops
        self.assertEqual([round(v) for v in self.arm.p[:3]], [100, 0, 15])   # program X50 (UCS origin at X50)

    def test_small_controller_queue_is_refilled(self):
        self.arm.queue_max = 3                                       # the controller takes only 3 ahead
        self.checked("arc.nc")
        self.run_cmd("mill_run", lift=10)
        self.assertTrue(self.wait_run_done(60), self.msgs())
        ids = [cid for _k, cid, _r in self.arm.queued]
        self.assertEqual(ids, list(range(1, len(ids) + 1)))

    def test_pause_button_holds_and_continue_resumes(self):
        self.checked("sq.nc")
        self.run_cmd("mill_run", lift=10)
        self.assertTrue(fakes.wait_for(lambda: (self.mill()["run"] or {}).get("done", 0) >= 4, 30, self.svc))
        self.run_cmd("mill_pause")
        self.assertTrue(self.arm.held)
        self.assertTrue(self.mill()["run"]["paused"])
        here = self.arm.p[:3].copy()
        fakes.wait_for(lambda: False, 0.4, self.svc)
        self.assertLess(float(np.linalg.norm(self.arm.p[:3] - here)), 1e-6)   # stands while held
        self.run_cmd("mill_continue")
        self.assertFalse(self.arm.held)
        self.assertTrue(self.wait_run_done(60), self.msgs())
        self.assertIn("Прогон в воздухе завершён", self.msgs(6))

    def test_run_needs_a_check_and_stop_stops_it(self):
        self.teach()
        self.run_cmd("mill_program", program="sq.nc")
        self.run_cmd("mill_run", lift=10)
        self.assertIn("сначала «Проверить»", self.msgs())
        self.checked("sq.nc")
        self.run_cmd("mill_run", lift=10)
        self.assertIsNotNone(self.mill()["run"])
        self.run_cmd("stop")
        self.assertIsNone(self.mill()["run"])

    def test_refusals(self):
        self.run_cmd("mill_check")
        self.assertIn("сначала задайте UCS", self.msgs())
        self.teach()
        self.run_cmd("mill_check")
        self.assertIn("откройте программу", self.msgs())
        P.save("bad.nc", "G1 X10\n")
        self.run_cmd("mill_program", program="bad.nc")
        self.run_cmd("mill_check")
        self.assertIn("в программе ошибки", self.msgs())
        self.run_cmd("mill_ucs_point", n=7)
        self.assertIn("точка 1, 2 или 3", self.msgs())


if __name__ == "__main__":
    unittest.main()
