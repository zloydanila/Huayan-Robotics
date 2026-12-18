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

    def test_camera_five_touches_and_quantized_servo(self):
        # Synthetic shallow cuts across the A4 envelope. Known wall, no USB device.
        state = dict(points=[[672, 266, 885], [667, 58, 885], [664, 266, 1180], [658, 58, 1180]],
                     live=dict(flange=[0, 0, 0, 92, -.52, 178]), limits=dict(rapid=150), speed_pct=100)
        self.file.write_text("G21 G90\nG0 Z5\nM3\nG0 X5 Y5\nG1 Z-.3 F100\n"
                             "G1 X205 Y292 F1800\nG0 Z5\nM5\nM30\n", encoding="utf-8")
        preview = self.file.parent / "build" / "example.html"
        result = replay(self.file, state, seed_j6=5, scan=True, preview=preview, log=lambda text: None)
        self.assertFalse(result["blocked"])
        self.assertEqual(result["survey"]["controls"], 5)
        self.assertGreater(result["survey"]["frames"], 1)
        self.assertLess(result["survey"]["max_z_error"], .05)
        self.assertGreater(result["metrics"]["joints_jerk"]["peak"], 0)
        transitions = result["metrics"]["transitions"]
        self.assertEqual(transitions["plunges"]["n"], 1)
        self.assertGreater(transitions["turns"]["max"], 0)
        self.assertEqual(len(result["pauses"]), 1)
        import json
        html = preview.read_text(encoding="utf-8")
        self.assertIn('"mode":"scan","surface":{"kind":"grid"', html)
        data = json.loads(html.split('id="program-data" type="application/json">')[1].split('</script>')[0])
        plan = data["playback"]
        self.assertEqual(plan["count"], result["samples"] - len(result["starts"]) + 1)
        self.assertAlmostEqual((plan["count"]-1)*plan["period"]/1000, result["plan_s"])
        optimized = replay(self.file, state, seed_j6=5, scan=True, optimize=True, log=lambda text: None)
        self.assertEqual(optimized["optimization"]["best"], plan["review"]["best"])
        selected = plan["review"].get("alternative", plan)
        self.assertEqual(selected["count"], optimized["samples"] - len(optimized["starts"]) + 1)
        self.assertEqual(result["pauses"], optimized["pauses"])
        self.assertEqual(result["final"], optimized["final"])
        self.assertLessEqual(optimized["plan_s"], result["plan_s"]*1.03)

    def test_corrupted_filtered_angle_is_rejected_before_first_packet(self):
        take = servo.JointFilter.take

        def bad_angle(filt, final=False):
            ready = take(filt, final=final)
            if ready:
                ready[-1][4] = .00001  # J5 rounds to zero on the wire
            return ready

        with patch.object(servo.JointFilter, "take", bad_angle):
            self.m.run()
            self.until(lambda: not self.m.job)
        self.assertIn("после фильтра", self.messages[-1])
        self.assertFalse(self.arm.packets)
        self.assertFalse(self.arm.starts)

    def test_first_point_is_the_actual_joints(self):
        """2026-12-18: IK от позы с округлением давал на старте 0,01-0,02° -- толчок."""
        first = []
        original = self.arm.servo_push

        def push(points):
            if not first:
                first.append(list(points[0]))
            original(points)
        self.arm.servo_push = push
        self.m.run(lift=10)
        joints = list(self.arm.read_joint_pose())
        self.until(lambda: first)
        self.assertEqual([round(v, 4) for v in first[0]], [round(v, 4) for v in joints])

    def test_approach_settles_then_short_miss_is_fixed_by_movel(self):
        """2026-12-18: после отхода на ускорении 2500 рука качалась, проверка этапа видела 0,72 мм."""
        self.m.run(lift=10)
        end = tuple(self.m.job["servo"]["chunks"][0]["poses"][-1])
        state = dict(fixed=False, calls=0)
        real = stream.target_error
        moves = []

        def error(arm, to):
            if not state["fixed"] and tuple(to) == end:
                state["calls"] += 1
                return 0.72, 0.0
            return real(arm, to)
        original = self.arm.move_to_pose

        def move(pose, **kw):
            moves.append((tuple(pose), kw))
            state["fixed"] = True
            return original(pose, **kw)
        self.arm.move_to_pose = move
        with patch.object(stream, "target_error", side_effect=error):
            self.until(lambda: self.m.job is None or self.m.job["servo"]["ci"] > 0)
        self.assertIsNotNone(self.m.job, self.messages[-2:])
        self.assertGreater(state["calls"], 1)                     # ждал успокоения, а не отказал сразу
        self.assertEqual(len(moves), 1)
        self.assertEqual(moves[0][0], end)
        self.assertLessEqual(moves[0][1]["speed_mm_s"], 10.0)
        self.assertTrue(any("доведена MoveL" in m for m in self.messages))

    def test_far_miss_still_stops(self):
        self.m.run(lift=10)
        end = tuple(self.m.job["servo"]["chunks"][0]["poses"][-1])
        real = stream.target_error
        with patch.object(stream, "target_error",
                          side_effect=lambda arm, to: (3.0, 0.0) if tuple(to) == end else real(arm, to)):
            self.until(lambda: self.m.job is None)
        self.assertTrue(any("не подтверждён (3.00 мм" in m for m in self.messages), self.messages[-2:])

    def test_approach_stages_use_gentle_acceleration(self):
        cmds = [dict(kind="L", to=(0.0, 0, 200, 180, 0, 0), speed=300.0, line=0, length=200.0, approach="отход"),
                dict(kind="L", to=(0.0, 0, 200.5, 180, 0, 0), speed=300.0, line=1, length=.5)]
        ch = servo.chunks(cmds, {}, (0.0, 0, 0, 180, 0, 0), 2500.0)
        import numpy as np
        z = ch[0]["poses"][:, 2]
        a = np.abs(np.diff(z, 2)) / servo.DT_S ** 2
        self.assertLess(a.max(), servo.APPROACH_ACC * 1.15)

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

    def test_service_cadence_keeps_up_with_five_ms_ik(self):
        self.check_cadence(10, .005)

    def test_explicit_slow_stream_handles_fifteen_ms_ik(self):
        self.check_cadence(20, .015)

    def test_full_transport_latency_with_slow_stream(self):
        from apps.mill.service import CHECK_TICK_S, TICK_S
        self.m.set_speed(20)
        self.m.run(lift=10, period_ms=20)

        def wrap(fn):
            def delayed(*args, **kwargs):
                self.clock.sleep(.012)
                return fn(*args, **kwargs)
            return delayed

        for name in ("read_tcp_pose", "read_joint_pose", "inverse_kin", "servo_can_push",
                     "servo_push", "servo_prepare", "servo_begin"):
            setattr(self.arm, name, wrap(getattr(self.arm, name)))
        for _ in range(5000):
            self.clock.sleep(CHECK_TICK_S if self.m.calculation_pending else TICK_S)
            self.m.tick()
            if not self.m.job:
                break
        self.assertIn("Прогон в воздухе завершён", self.messages[-1])
        self.assertIsNone(self.m.last_servo_error)
        self.assertEqual(len(self.arm.starts), 6)

    def test_period_change_requires_fresh_long_move_confirmation(self):
        with patch.object(M, "LONG_MOVE_MM", 0):
            self.m.command("run", lift=10, period_ms=10)
            self.assertIsNone(self.m.job)
            self.m.command("run", lift=10, period_ms=20)
            self.assertIsNone(self.m.job)
            self.m.command("run", lift=10, period_ms=20)
            self.assertEqual(self.m.job["servo"]["dt"], .02)

    def test_invalid_period_cannot_fall_back_to_another_speed(self):
        with self.assertRaisesRegex(RuntimeError, "Период"):
            self.m.command("run", lift=10, period_ms=5)
        self.m.set_mode("queue")
        with self.assertRaisesRegex(RuntimeError, "Период"):
            self.m.command("run", lift=10, period_ms=20)
        self.assertIsNone(self.m.job)

    def test_slow_stream_also_rejects_insufficient_rate(self):
        from apps.mill.service import CHECK_TICK_S
        self.m.set_speed(5)
        self.m.command("run", lift=10, period_ms=20)
        original = self.arm.inverse_kin

        def slow(*args):
            self.clock.sleep(.024)
            return original(*args)

        self.arm.inverse_kin = slow
        for _ in range(100):
            self.clock.sleep(CHECK_TICK_S)
            self.m.tick()
            if not self.m.job:
                break
        self.assertIn("нужно больше 50", self.messages[-1])
        self.assertEqual(self.m.last_servo_error["period_ms"], 20)
        self.assertFalse(self.arm.starts)

    def check_cadence(self, period_ms, delay):
        from apps.mill.service import CHECK_TICK_S, TICK_S
        self.m.command("run", lift=10, period_ms=period_ms)
        self.assertEqual(self.m.snapshot()["run"]["servo"]["period_ms"], period_ms)
        solve = self.arm.inverse_kin
        reads = []
        can_push = self.arm.servo_can_push

        def delayed(*args):
            self.clock.sleep(delay)
            return solve(*args)

        def poll(size):
            reads.append(self.clock.now)
            return can_push(size)

        start = self.arm.servo_begin
        def launch(dt, lookahead):
            self.assertEqual(dt, period_ms / 1000)
            start(dt, lookahead)
        self.arm.servo_begin = launch
        self.arm.inverse_kin, self.arm.servo_can_push = delayed, poll
        for _ in range(1500):
            self.clock.sleep(CHECK_TICK_S if self.m.calculation_pending else TICK_S)
            self.m.tick()
            if not self.m.job:
                break
        self.assertIn("Прогон в воздухе завершён", self.messages[-1])
        self.assertIsNone(self.m.last_servo_error)
        self.assertGreater(min(b-a for a, b in zip(reads, reads[1:])), .020)
        self.assertFalse(self.m.calculation_pending)

    def test_missing_last_batch_prevents_start(self):
        self.m.run()
        original = self.arm.servo_push
        def drop(points):
            original(points)
            sv = self.m.job["servo"]
            if self.arm.count >= min(100, len(sv["chunks"][0]["poses"])):
                self.arm.transport.accepted -= 1
        self.arm.servo_push = drop
        self.until(lambda: not self.m.job)
        self.assertFalse(self.arm.starts)
        # Отставание счётчика -- не мгновенный СТОП, а ожидание с пределом (2026-12-15): стоп до старта,
        # на этапе дозаливки или проверки буфера.
        self.assertIn(self.m.last_servo_error["phase"], ("prefill", "verify"), self.m.last_servo_error)
        self.assertRegex(self.m.last_servo_error["reason"], "не учёл пачку|буфер")

    def test_pending_push_expires_during_state_read(self):
        self.m.run(lift=10)
        poll = self.arm.servo_can_push
        def delay(size):
            ready = poll(size)
            if self.m.job["servo"]["started"] is not None:
                self.clock.sleep(3)
            return ready
        self.arm.servo_can_push = delay
        self.until(lambda: not self.m.job)
        self.assertIn("за время опроса", self.messages[-1])
        self.assertEqual(self.m.last_servo_error["phase"], "ReadServoEsJState")
        self.assertTrue(self.m.last_servo_error["started"])

    def test_preflight_and_controller_errors_have_different_diagnostics(self):
        self.m.check = None
        with self.assertRaisesRegex(RuntimeError, "Проверить"):
            self.m.command("run")
        self.assertEqual(self.m.last_servo_error["phase"], "preflight")
        self.m.start_check()
        self.until(lambda: not self.m._check_job)
        self.m.command("run")
        with patch.object(self.arm, "servo_begin", side_effect=RuntimeError("StartServoEsJ failed: code=40014")):
            self.until(lambda: not self.m.job)
        err = self.m.snapshot()["last_servo_error"]
        self.assertEqual((err["phase"], err["code"]), ("StartServoEsJ", 40014))
        self.assertGreater(err["accepted"], 0)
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
        with self.assertRaisesRegex(RuntimeError, "Проверить"):
            self.m.command("run")
        self.assertEqual(self.m.last_servo_error["code"], 40072)
        self.assertEqual(self.m.last_servo_error["phase"], "PushServoEsJ")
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
