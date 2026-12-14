"""Offline regression of the complete panel machine, including controller faults."""
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from experiments.milling.servo_cycle_sim import Clock, M, P, ReplayArm, paths, replay, sim
from rawshan.processes.milling import gcode, servo, stream

PART = "G21 G90\nG0 Z5\nM3\nG4 P0.1\nG0 X2 Y2\nG1 Z-0.4 F600\nX50\nY30\nG0 Z5\nG4 P0.25\nM5\nM30\n"


class Cycle(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.file = Path(tmp.name, "job.nc")
        self.file.write_text(PART, encoding="utf-8")
        self.clock = Clock()
        for obj, key, value in ((paths, "MILLING_DIR", tmp.name), (sim, "time", self.clock), (M, "time", self.clock)):
            context = patch.object(obj, key, value)
            context.start()
            self.addCleanup(context.stop)
        self.messages = []
        self.arm = ReplayArm((0, 0, 0, 180, 0, 0), 250)
        self.m = M.Machine(self.arm, lambda text, *a: self.messages.append(text), str(Path(tmp.name, "settings.json")))
        self.m.on_connect()
        P.save("job.nc", PART)
        self.m.open_program("job.nc")
        for i, p in enumerate(((50, 0, 0), (150, 0, 0), (50, 80, 0), (150, 80, 1)), 1):
            self.arm.p[:3] = p
            self.m.ucs_point(i)
        self.m.tool_axis_from_points()
        self.m.set_mode("servo")
        self.m.set_speed(100)
        self.m.start_check()
        self.until(lambda: not self.m._check_job)
        self.assertEqual(self.m.check["worst"], "ok")

    def until(self, condition):
        for _ in range(1500):
            self.clock.sleep(.05)
            self.m.tick()
            if condition():
                return
        self.fail(str(self.messages[-2:]))

    def test_e10_wall_at_zero_cut_and_air(self):
        state = dict(points=[[670, 260, 880], [670, 160, 880], [670, 260, 960], [669, 160, 960]],
                     live=dict(flange=[0, 0, 0, 92, 0, 178]), limits=dict(rapid=80), speed_pct=100)
        for lift in (0, 10):
            result = replay(self.file, state, lift=lift, log=lambda text: None)
            self.assertFalse(result["blocked"])
            self.assertEqual(result["zero"], [0, 0, 0])
            self.assertEqual(result["final"], [50, 30, 5 + lift])
            self.assertEqual(len(result["pauses"]), int(not lift))
            self.assertTrue(all(result["starts"]))
            self.assertGreater(result["samples"], 500)

    def test_no_start_if_stopped_during_prefill(self):
        self.m.run()
        original = self.arm.servo_push
        def stop_after_push(pts):
            original(pts)
            self.m.stop_requested = lambda: True
        self.arm.servo_push = stop_after_push
        self.until(lambda: self.arm.packets)
        self.assertFalse(self.arm.starts)
        status = self.m.snapshot()["run"]["servo"]
        self.assertEqual(status["phase"], "prefill")
        self.assertEqual(status["accepted"], self.arm.count)
        self.m.stop()
        self.assertIsNone(self.arm.servo)

    def test_never_ready_timeout(self):
        self.arm.servo_can_push = lambda size: False
        self.m.run()
        self.until(lambda: not self.m.job)
        self.assertIn("буфер", self.messages[-1])
        self.assertFalse(self.arm.starts)
        self.assertIsNone(self.m.check)

    def test_no_stale_joints_after_m3(self):
        self.m.run()
        self.until(lambda: self.m.job["paused"])
        starts = len(self.arm.starts)
        self.arm.p[0] += 3
        self.m.resume()
        self.m.tick()
        self.assertIn("не подтверждён", self.messages[-1])
        self.assertIsNone(self.m.job)
        self.assertEqual(len(self.arm.starts), starts)

    def test_underflow_stops_without_another_push(self):
        self.m.run(lift=10)
        self.until(lambda: self.m.job["servo"]["started"] and
                   self.m.job["servo"]["k_push"] < len(self.m.job["servo"]["chunks"][self.m.job["servo"]["ci"]]["poses"]))
        count = self.arm.count
        self.clock.sleep(3)
        self.m.tick()
        self.assertEqual(self.arm.count, count)
        self.assertIsNone(self.m.job)
        self.assertIn("запас", self.messages[-1])
        self.assertIsNone(self.m.resume_at)

    def test_slow_inverse_kinematics_does_not_start_long_chunk(self):
        self.m.set_speed(5)
        self.m.run()
        original = self.arm.inverse_kin

        def slow(*args):
            self.clock.sleep(.015)
            return original(*args)

        self.arm.inverse_kin = slow
        self.until(lambda: not self.m.job)
        self.assertIn("слишком медленный", self.messages[-1])
        self.assertFalse(self.arm.starts)

    def test_no_launch_if_joints_change_after_prefill(self):
        self.m.run()
        read = self.arm.read_joint_pose

        def changed():
            q = list(read())
            if self.arm.count:
                q[5] += 360
            return q

        self.arm.read_joint_pose = changed
        self.until(lambda: not self.m.job)
        self.assertIn("Суставы сдвинулись", self.messages[-1])
        self.assertFalse(self.arm.starts)

    def test_break_in_feedback_clears_check_and_resume(self):
        self.m.run()
        self.until(lambda: self.arm.starts)
        with patch.object(self.arm, "read_tcp_pose", side_effect=RuntimeError("read failure")):
            with self.assertRaisesRegex(RuntimeError, "read failure"):
                self.m.tick()
        self.assertIsNone(self.m.check)
        self.assertIsNone(self.m.job)
        self.assertIsNone(self.m.resume_at)
        self.assertIsNone(self.arm.servo)

    def test_40072_on_second_push(self):
        self.m.set_speed(5)
        self.m.run()
        push = self.arm.servo_push
        def reject(points):
            if self.arm.count:
                raise RuntimeError("PushServoEsJ failed: code=40072")
            push(points)
        self.arm.servo_push = reject
        self.until(lambda: not self.m.job)
        self.assertEqual(self.m.last_servo_error["first_index"], 25)
        self.assertEqual(self.arm.count, 25)
        self.assertFalse(self.arm.starts)

    def test_changed_program_and_confirmation(self):
        old = self.m.ucs_targets()
        P.save("job.nc", PART.replace("X50", "X120"))
        self.assertNotEqual(self.m.ucs_targets()["size"], old["size"])
        with self.assertRaisesRegex(RuntimeError, "изменён"):
            self.m.run()
        target = (500, 0, 0, 180, 0, 0)
        self.assertFalse(self.m._long_move_ok(target, "к точке 2"))
        self.assertFalse(self.m._long_move_ok(target, "к началу", ("servo", 10)))
        self.assertFalse(self.m._long_move_ok(target, "к началу", ("servo", 0)))
        self.assertTrue(self.m._long_move_ok(target, "к началу", ("servo", 0)))

    def test_resume_first_g0_never_approaches_synthetic_zero(self):
        self.m.run(from_line=2)
        cmds = self.m.job["cmds"]
        self.assertNotIn("подвод", [c.get("approach") for c in cmds])
        self.assertEqual(cmds[2]["line"], 2)
        self.assertEqual(cmds[2]["to"][2], 5)

    def test_terminal_g4_and_pause_order(self):
        for mode in ("servo", "queue"):
            self.m.set_mode(mode)
            self.m.run()
            job = self.m.job
            self.until(lambda: job["paused"])
            self.assertIn("включите", job["prompt"])
            self.m.resume()
            self.until(lambda: not self.m.job)
            self.assertIn("выполнена", self.messages[-1])
            if mode == "servo":
                self.assertEqual(job["servo"]["chunks"][-1]["seconds"], .25)
            else:
                self.assertNotIn("post_dwell_s", job["cmds"][-1])

    def test_stream_sample_limit_before_allocation(self):
        self.m.run()
        job = self.m.job
        with patch.object(servo, "MAX_SAMPLES", 10), self.assertRaisesRegex(RuntimeError, "Слишком много"):
            servo.chunks(job["cmds"], job["pauses"], job["start_pose"], 1000)

    def test_spindle_before_first_feed_and_dwell(self):
        prog = gcode.parse("M3 S3000\nG4 P1\nG1 Z-1 F120\nG1 X20\nM30")
        cmds, pauses = stream.build(prog, (0,)*6, (0,)*3, (180,0,0), (0,)*3, (0,0,30))
        self.assertEqual(cmds[0]["approach"], "подвод")
        self.assertIn(0, pauses)
        chunks = servo.chunks(cmds, pauses, (0,0,30,180,0,0), 500)
        self.assertEqual(chunks[0]["pause_k"], 0)
        self.assertEqual(chunks[0]["seconds"], 1)
