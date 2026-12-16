"""Painting on the robot, without the robot: the spray plan -> the controller's MoveL queue + where the valve
opens and closes (run.py), and the whole process on the station with the fake arm -- plan from a scan
folder, IK check, air run (the valve never opens), paint run (opens / closes at the stroke ends), STOP and
pause close it (~40 s)."""
import concurrent.futures
import json
import os
import tempfile
import time
import unittest

import numpy as np

import fakes
from rawshan.calib.collect import pose_to_T
from rawshan.processes.paint import process as PP
from rawshan.processes.paint import run as R
from rawshan.processes.paint import spray_path as SP
from rawshan.scan.object.geometry import camera_T

X = pose_to_T([0.0, 0.0, 200.0, 0.0, 0.0, 0.0])          # the gun 20 cm out along the flange's z


def _plate(n=20000, size=(200.0, 150.0), at=(550.0, 0.0), z=100.0, seed=0):
    rng = np.random.default_rng(seed)
    return np.c_[rng.uniform(at[0] - size[0] / 2, at[0] + size[0] / 2, n),
                 rng.uniform(at[1] - size[1] / 2, at[1] + size[1] / 2, n), np.full(n, z)]


class Build(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.plan = SP.plan_spray(_plate(), SP.SpraySettings(balance_iters=0))
        cls.cmds, cls.ev = R.build(cls.plan, X, (400.0, 0.0, 600.0, 180.0, 0.0, 0.0), open_lead_mm=15, close_lead_mm=10)

    def test_poses_put_the_gun_where_the_plan_says(self):
        for c in self.cmds:
            if c["wp"] > 0:
                w = self.plan.waypoints[c["wp"]]
                self.assertTrue(np.allclose(camera_T(c["to"], X), w.T(), atol=1e-3))

    def test_approach_goes_up_first_and_ends_up(self):
        self.assertGreaterEqual(self.cmds[0]["to"][2], 600.0)
        self.assertEqual(self.cmds[0]["to"][:2], (400.0, 0.0))
        self.assertGreater(self.cmds[-1]["to"][2], self.cmds[-2]["to"][2])
        self.assertEqual(self.cmds[-1]["radius"], 0.0)

    def test_valve_events_bracket_every_sprayed_stretch(self):
        on = [e["on"] for e in self.ev]
        self.assertEqual(on, [True, False] * (len(on) // 2))
        self.assertGreater(len(on), 2)
        for a, b in zip(self.ev[::2], self.ev[1::2]):
            inside = self.cmds[a["cmd"] + 1: b["cmd"] + 1]
            self.assertTrue(all(c["spray"] for c in inside))
            self.assertFalse(self.cmds[a["cmd"]]["spray"])
            self.assertEqual(a["lead"], 15)
            self.assertEqual(b["lead"], 10)
        sprayed = {k for a, b in zip(self.ev[::2], self.ev[1::2]) for k in range(a["cmd"] + 1, b["cmd"] + 1)}
        self.assertEqual(sprayed, {k for k, c in enumerate(self.cmds) if c["spray"]})

    def test_air_run_never_sprays_and_can_keep_off(self):
        cmds, ev = R.build(self.plan, X, (400.0, 0.0, 600.0, 180.0, 0.0, 0.0), air=True, standoff_extra_mm=50.0)
        self.assertEqual(ev, [])
        self.assertFalse(any(c["spray"] for c in cmds))
        k = next(i for i, c in enumerate(self.cmds) if c["spray"])
        self.assertAlmostEqual(cmds[k]["to"][2] - self.cmds[k]["to"][2], 50.0, delta=0.01)     # gun points down

    def test_flange_speed_keeps_the_plan_timing(self):
        for c in self.cmds:
            if c["spray"]:
                w = self.plan.waypoints[c["wp"]]
                self.assertAlmostEqual(c["speed"], w.speed, delta=1.0)         # flat: no wrist turn


class ConcurrentCheck(unittest.TestCase):
    def test_completed_ik_survives_slow_body_check(self):
        from unittest.mock import Mock, patch

        def ik():
            yield 1, 1
            return dict(worst="warn", statuses=[("warn", "joint")], issues=[("warn", "joint")])

        with patch.object(PP.PaintProcess, "_load_store", return_value={}):
            process = PP.PaintProcess(Mock())
        process._job = dict(job=ik(), ik=None, key=(), away=0., t0=time.monotonic())
        thread = Mock()
        thread.is_alive.side_effect = [True, False]
        process._collide = dict(thread=thread, error=None,
                                result=dict(ok=True, min_part_mm=100., min_table_mm=100.))
        process._check_tick()
        self.assertIsNone(process.check)
        process._check_tick()
        self.assertEqual(process.check["worst"], "warn")
        self.assertEqual(process.check["ik"]["counts"]["warn"], 1)


class PaintOnStation(unittest.TestCase):
    def setUp(self):
        import open3d as o3d
        from rawshan.scan.object import store
        from rawshan.scan.object import table as OT
        tmp = tempfile.mkdtemp(prefix="rawshan_paint_")
        self._old = (store.OBJECTS_DIR, OT.TABLE_FILE, PP.store_file)
        store.OBJECTS_DIR = os.path.join(tmp, "objects")
        OT.TABLE_FILE = os.path.join(tmp, "object_table.json")          # never the robot's own files
        PP.store_file = lambda: os.path.join(tmp, "paint.json")
        OT.save(dict(n=[0.0, 0.0, 1.0], d=0.0, center=[550.0, 0.0, 0.0]))
        scan = os.path.join(store.OBJECTS_DIR, "20261204_120000")
        os.makedirs(scan)
        o3d.io.write_point_cloud(os.path.join(scan, "model.ply"),
                                 o3d.geometry.PointCloud(o3d.utility.Vector3dVector(_plate(size=(160.0, 90.0)) / 1000.0)))
        os.makedirs(os.path.join(scan, "shot_01"))
        with open(os.path.join(scan, "shot_01", "meta.json"), "w") as f:        # one view of the scan
            json.dump(dict(pose=[520.0, 0.0, 560.0, 180.0, 0.0, 0.0]), f)
        self.svc, self.arm = fakes.make_service(calibrated=True)
        self.arm.p[:] = (450.0, 0.0, 520.0, 180.0, 0.0, 0.0)
        # the part check: no part in the fake camera's picture -- a stand-in for the ICP, in this process
        self._old_job = PP.VERIFY_JOB
        self.verify_shift = 0.8
        PP.VERIFY_JOB = lambda *a: dict(matched=True, shift_mm=self.verify_shift, turn_deg=0.0, fitness=0.97,
                                        points=5000)
        self.svc._pool = concurrent.futures.ThreadPoolExecutor(1)
        self.cmd("select_process", process="paint")
        self.cmd("paint_settings", speed=400)

    def tearDown(self):
        from rawshan.scan.object import store
        from rawshan.scan.object import table as OT
        self.svc.shutdown()
        PP.VERIFY_JOB = self._old_job
        store.OBJECTS_DIR, OT.TABLE_FILE, PP.store_file = self._old

    def cmd(self, _c, **kw):
        self.svc.command(_c, **kw)
        time.sleep(0.3)

    def paint(self):
        return self.svc.snapshot()["paint"]

    def msgs(self, n=4):
        return " | ".join(fakes.last_messages(self.svc, n))

    def plan_and_check(self, away=0.0):
        self.cmd("paint_plan")
        self.assertTrue(fakes.wait_for(lambda: self.paint()["plan"] is not None, 60, self.svc), self.msgs())
        self.cmd("paint_check", away=away)
        self.assertTrue(fakes.wait_for(lambda: self.paint()["check"] is not None, 60, self.svc), self.msgs())
        self.assertEqual(self.paint()["check"]["worst"], "ok", self.msgs())

    def start(self, **kw):
        self.svc.heartbeat()
        self.cmd("paint_run", **kw)
        if not self.svc.snapshot().get("scan"):
            self.cmd("paint_run", **kw)                        # a long first move: the second press
        self.assertTrue(fakes.wait_for(lambda: (self.svc.snapshot().get("scan") or {}).get("kind") == "paint", 5,
                                       self.svc), self.msgs())

    def wait_end(self, t=90):
        self.assertTrue(fakes.wait_for(lambda: self.svc.snapshot().get("scan") is None, t, self.svc), self.msgs())

    def test_settings_and_gun_changes_invalidate_checked_plan(self):
        self.plan_and_check()
        self.cmd("paint_settings", speed=300)
        self.assertIsNone(self.paint()["plan"])
        self.assertIsNone(self.paint()["check"])
        self.plan_and_check()
        self.cmd("paint_gun", z=230)
        self.assertIsNone(self.paint()["plan"])
        self.assertIsNone(self.paint()["check"])

    def test_failed_replan_cannot_run_previous_scan(self):
        self.plan_and_check()
        self.cmd("paint_plan", scan="missing")
        self.assertIsNone(self.paint()["plan"])
        self.assertIsNone(self.paint()["check"])

    def test_invalid_multifield_edit_is_atomic(self):
        before = self.paint()
        self.cmd("paint_settings", fan=120, speed=-1)
        self.cmd("paint_gun", z=233, close_lead=-1)
        self.assertEqual(self.paint()["gun_tcp"], before["gun_tcp"])
        self.assertEqual(self.paint()["settings"], before["settings"])

    def test_run_needs_plan_and_check(self):
        def expect_refusal(step):
            # The worker publishes its snapshot asynchronously. The plan itself
            # also mentions «Проверить», so match the actual command refusal.
            self.svc.command("paint_run", air=1)
            refusal = f"Команда «paint_run» не выполнена: сначала «{step}»"
            self.assertTrue(fakes.wait_for(lambda: refusal in self.msgs(), 5, self.svc), self.msgs())
            self.assertIsNone(self.svc.snapshot().get("scan"))

        expect_refusal("Траектория")
        self.cmd("paint_plan")
        self.assertTrue(fakes.wait_for(lambda: self.paint()["plan"] is not None, 60, self.svc), self.msgs())
        expect_refusal("Проверить")

    def test_air_run_never_opens_the_valve(self):
        self.plan_and_check(away=30.0)
        self.start(air=1, away=30.0)
        self.wait_end()
        self.assertIn("Прогон в воздухе завершён", self.msgs(6))
        self.assertFalse(any(on for _, _, _, on, _, _, _ in self.arm.io_log))
        self.assertGreater(len(self.arm.queued), 10)

    def test_paint_run_opens_and_closes_at_the_stroke_ends(self):
        self.plan_and_check()
        self.start(air=0)
        self.wait_end()
        self.assertIn("Покраска завершена", self.msgs(6))
        log = [e for e in self.arm.io_log if e[1] == "now"]
        states = [on for _, _, _, on, _, _, _ in log]
        self.assertIn(True, states)
        self.assertFalse(self.arm.do.get(1, False))                        # closed at the end
        opens = [i for i in range(1, len(states)) if states[i] and not states[i - 1]] + ([0] if states[0] else [])
        closes = [i for i in range(1, len(states)) if not states[i] and states[i - 1]]
        self.assertEqual(len(opens), len(closes))
        self.assertGreaterEqual(len(opens), 2)                              # a stripe after a stripe
        # where it opened: on the plan's spray start (flange within lead + a few ticks of travel)
        plan = self.svc.process.plan
        cmds, ev = R.build(plan, self.svc.process.T_flange_gun(), (0, 0, 0, 180.0, 0, 0))
        starts = [np.asarray(e["at"]) for e in ev if e["on"]]
        for i in opens:
            d = min(float(np.linalg.norm(np.asarray(log[i][4]) - s)) for s in starts)
            self.assertLess(d, 15.0 + 400.0 * 0.12, d)

    def test_stop_and_pause_close_the_valve(self):
        self.plan_and_check()
        self.start(air=0)
        self.assertTrue(fakes.wait_for(lambda: self.arm.do.get(1, False), 60, self.svc), self.msgs())
        self.cmd("paint_pause")
        self.assertFalse(self.arm.do.get(1, False))
        self.assertTrue(self.paint()["run"]["paused"])
        self.cmd("paint_continue")
        self.assertTrue(self.arm.do.get(1, False) or not self.paint()["run"]["valve"])
        self.cmd("stop")
        self.assertIsNone(self.svc.snapshot().get("scan"))
        self.assertFalse(self.arm.do.get(1, False))

    def test_paint_checks_the_part_first_and_stops_if_it_moved(self):
        self.plan_and_check()
        self.verify_shift = 9.0
        self.start(air=0)
        self.wait_end(60)
        self.assertIn("сдвинута на 9.0 мм", self.msgs(6))
        self.assertFalse(any(on for _, _, _, on, _, _, _ in self.arm.io_log))   # never opened
        self.assertIn(tuple(np.round([520.0, 0.0, 560.0], 1)), [tuple(np.round(m[:3], 1)) for m in self.arm.moves])

    def test_paint_needs_the_part_check(self):
        self.plan_and_check()
        self.cmd("paint_run", air=0, verify=0)
        self.assertIn("сверка детали обязательна", self.msgs())
        self.assertIsNone(self.svc.snapshot().get("scan"))

    def test_the_part_check_goes_to_a_scan_view_and_back(self):
        self.plan_and_check()
        start = tuple(self.arm.p[:3])
        self.start(air=0)
        self.wait_end()
        self.assertIn("деталь на месте", self.msgs(12))
        moves = [tuple(np.round(m[:3], 1)) for m in self.arm.moves]
        self.assertIn((520.0, 0.0, 560.0), moves)
        self.assertIn(tuple(np.round(start, 1)), moves)                    # back where the check was made from
        runs = os.listdir(os.path.join(self.svc.process._scan_dir(), "paint_runs"))
        self.assertEqual(len(runs), 1)
        with open(os.path.join(self.svc.process._scan_dir(), "paint_runs", runs[0]), encoding="utf-8") as f:
            j = json.load(f)
        self.assertTrue(j["finished"])
        self.assertEqual(j["verify"]["verdict"], "ok")
        self.assertTrue(j["valve"])

    def test_continue_after_pause_restarts_the_stripe(self):
        self.plan_and_check()
        self.start(air=0)
        self.assertTrue(fakes.wait_for(lambda: self.arm.do.get(1, False), 60, self.svc), self.msgs())
        time.sleep(0.4)
        self.cmd("paint_pause")
        s = self.svc._scan
        k = s["cur"]
        wp = s["cmds"][k]["wp"]
        self.cmd("paint_continue")
        s = self.svc._scan
        self.assertFalse(self.arm.do.get(1, False))                        # not opened where the gun stood
        self.assertEqual(s["from_wp"], self.svc.process._stripe_start(wp))
        self.assertLessEqual(s["from_wp"], wp)
        self.assertEqual(s["cmds"][0]["wp"], -1)                             # up first
        self.wait_end()
        self.assertIn("Покраска завершена", self.msgs(6))

    def test_resume_after_stop_from_the_stripe(self):
        self.plan_and_check()
        self.start(air=1)
        self.assertTrue(fakes.wait_for(lambda: (self.paint().get("run") or {}).get("done", 0) > 12, 60, self.svc),
                        self.msgs())
        self.cmd("stop")
        rs = self.paint()["resume"]
        self.assertIsNotNone(rs, self.msgs())
        self.assertGreater(rs["wp"], 0)
        self.start(air=1, resume=1)
        self.assertEqual(self.svc._scan["from_wp"], rs["wp"])
        self.wait_end()
        self.assertIsNone(self.paint()["resume"])

    def test_target_mode_arms_the_controller(self):
        self.cmd("paint_gun", io_mode="target", open_lead=20, close_lead=12)
        self.plan_and_check()
        self.start(air=0)
        self.wait_end()
        armed = [e for e in self.arm.io_log if e[1] == "armed"]
        self.assertGreaterEqual(len(armed), 4)
        self.assertEqual([on for _, _, _, on, _, _, _ in armed], [True, False] * (len(armed) // 2))
        self.assertEqual({d for *_, d in armed}, {20.0, 12.0})
        self.assertFalse(self.arm.do.get(1, False))                        # and off after the job, for sure


if __name__ == "__main__":
    unittest.main()
