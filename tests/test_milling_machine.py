"""Фрезерный «станок» без станции (rawshan/processes/milling/machine.py) на поддельной руке: инструмент,
UCS по трём точкам, ноль, «Проверить», запуск очередью MoveL / MoveC, пауза, M3, СТОП."""
import os
import tempfile
import time
import unittest
from unittest.mock import patch

import numpy as np

import fakes
from rawshan.core import paths
from rawshan.processes.milling import programs as P
from rawshan.processes.milling.machine import Machine

SQUARE = "G21 G90\nG0 Z5\nG0 X0 Y0\nG1 Z-1 F600\nG1 X50\nY30\nX0\nY0\nG0 Z5\nM30\n"
SPINDLE = "G21 G90\nG0 Z5\nM3 S12000\nG0 X0 Y0\nG1 Z-1 F1200\nG1 X20\nG0 Z5\nM5\nM30\n"
ARCS = "G21 G90\nG0 Z5\nG0 X10 Y0\nG1 Z-1 F1800\nG2 X10 Y0 I10 J0\nG1 X30\nG3 X50 Y0 I10 J0\nG0 Z5\nM30\n"
DWELL = "G21 G90\nG0 Z5\nG0 X0 Y0\nG1 Z-1 F600\nG1 X10\nG4 P0.6\nG1 X20\nG0 Z5\nM30\n"


class MachineTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.mkdtemp()
        self._old = paths.MILLING_DIR
        paths.MILLING_DIR = os.path.join(tmp, "programs")       # никогда не данные робота
        self.store = os.path.join(tmp, "milling.json")
        self.log = []
        self.arm = fakes.FakeArm()
        self.m = Machine(self.arm, lambda text, level="info": self.log.append((level, text)), self.store)
        self.m.on_connect()
        for name, text in (("sq.nc", SQUARE), ("sp.nc", SPINDLE), ("arc.nc", ARCS), ("dw.nc", DWELL)):
            P.save(name, text)

    def tearDown(self):
        paths.MILLING_DIR = self._old

    def last(self, n=4):
        return " | ".join(t for _l, t in self.log[-n:])

    def ticks(self, until, timeout=60.0):
        """Такты, как у сервиса (~50 Гц), пока until() не станет True."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            self.m.tick()
            if until():
                return True
            time.sleep(0.02)
        return False

    def touch(self, n, xyz):
        self.arm.p[:3] = xyz
        self.arm.p[3:] = (180.0, 0, 0)                            # Z фланца вниз, как на роботе
        self.m.tick()
        self.m.command("ucs_point", n=n)

    def teach(self, origin_x=50.0):
        self.touch(1, (origin_x, 0, 0))
        self.touch(2, (origin_x + 100, 0, 0))
        self.touch(3, (origin_x, 100, 0))
        self.m.command("ucs_tool")

    def checked(self, program):
        self.teach()
        self.m.command("program", program=program)
        self.m.command("check")
        self.assertTrue(self.ticks(lambda: self.m.check is not None, 30), self.last())
        self.arm.p[:3] = (60, 10, 30)                            # над деталью
        self.arm.p[3:] = (180.0, 0, 0)
        self.m.tick()

    # --- инструмент, UCS, ноль -----------------------------------------------------------------------

    def test_ucs_zero_save_load(self):
        self.teach()
        self.assertIn("UCS по трём касаниям", self.last())
        snap = self.m.snapshot()
        self.assertAlmostEqual(snap["ucs_points"][1][0], 100.0, places=3)
        self.arm.p[:3] = (60, 20, 5)
        self.m.tick()
        self.m.command("zero_here", x=10, y=20, z=5)
        self.assertEqual([round(v, 3) for v in self.m.zero], [10.0, 20.0, 5.0])
        self.assertEqual([round(v, 2) for v in self.m.snapshot()["live"]["prog"]], [0.0, 0.0, 0.0])
        self.m.command("ucs_save", ucs="Стол 1")
        self.m.command("zero_reset")
        self.m.command("ucs_load", ucs="Стол 1")
        self.assertEqual([round(v, 3) for v in self.m.zero], [10.0, 20.0, 5.0])
        self.m.command("ucs_delete", ucs="Стол 1")
        self.assertEqual(self.m.snapshot()["saved"], [])

    def test_xy_zero_never_copies_clearance_or_previous_z(self):
        self.teach()
        self.arm.p[:3] = (55.541, 49.297, -2.347)
        self.m.tick()
        for args in ({}, dict(x=5.54, y=49.3, z=1.94)):
            with self.assertRaisesRegex(RuntimeError, "Подтвердите"):
                self.m.command("zero_here", **args)
        self.assertEqual(self.m.zero, [0., 0., 0.])
        self.m.command("zero_here", x=5.54, y=49.3, z=-2.35)
        self.assertEqual(self.m.zero[2], -2.347)
        self.arm.p[2] = 1.94
        self.m.command("zero_xy")
        self.assertEqual(self.m.zero, [5.541, 49.297, 0.])

    def test_air_lift_must_clear_program_depth_including_offset(self):
        self.teach()
        self.m.zero = [0., 0., -2.347]
        self.m.open_program("sq.nc")
        self.m.start_check()
        self.assertTrue(self.ticks(lambda: self.m.check is not None, 3))
        self.assertAlmostEqual(self.m.check["min_z"], -3.347)
        with self.assertRaisesRegex(RuntimeError, "достигает поверхности"):
            self.m.command("run", lift=3, force=1)
        self.assertIsNone(self.m.job)

    def test_wall_offset_outside_rejected_before_check_or_run(self):
        self.wall(0.)
        self.m.zero = [5.541, 51., -2.347]
        for mode in ("servo", "queue"):
            self.m.command("mode", mode=mode)
            with self.assertRaisesRegex(RuntimeError, "вне четырёх"):
                self.m.command("run", lift=10)
        with self.assertRaisesRegex(RuntimeError, "вне четырёх"):
            self.m.command("check")
        self.assertIsNone(self.m.check)
        self.assertIsNone(self.m.job)
        self.assertEqual(self.arm.queued, [])
        self.assertEqual(self.arm.servo_log, [])

    def test_old_three_point_ucs_is_refused(self):
        self.m._store["ucs"]["старый"] = dict(pose=[0, 0, 0, 0, 0, 0], points=[None] * 3, zero=[0, 0, 0])
        with self.assertRaises(RuntimeError) as e:
            self.m.command("ucs_load", ucs="старый")
        self.assertIn("снимите его заново", str(e.exception))
        self.assertIsNone(self.m.ucs)

    def test_needs_the_arm(self):
        m = Machine(None, lambda *a, **k: None, self.store)
        with self.assertRaises(RuntimeError):
            m.command("ucs_point", n=1)
        m.tick()                                                 # без руки такт ничего не делает
        self.assertFalse(m.snapshot()["connected"])

    # --- проверка и запуск ---------------------------------------------------------------------------

    def test_run_needs_a_fresh_check(self):
        self.teach()
        self.m.command("program", program="sq.nc")
        with self.assertRaises(RuntimeError):
            self.m.command("run", lift=10)
        self.checked("sq.nc")
        self.m.command("tool_axis", ax=0, ay=1)                  # что-то поменяли -- проверка снова нужна
        self.assertIsNone(self.m.check)
        with self.assertRaises(RuntimeError):
            self.m.command("run", lift=10)

    def test_second_start_is_refused_while_a_program_runs(self):
        self.m.job = dict(cmds=[])                       # «программа идёт»: так выглядит запущенное задание
        with self.assertRaises(RuntimeError) as e:
            self.m.run(lift=10)
        self.assertIn("уже идёт", str(e.exception))

    def test_stop_survives_a_job_without_commands(self):
        self.m.job = dict(servo=None)                    # недоделанное задание (внутренняя ошибка посреди запуска)
        self.m.stop("внутренняя ошибка")                 # аварийный путь не падает на «с какой строки продолжать»
        self.assertIsNone(self.m.job)

    def test_g4_dwell_holds_the_next_move(self):
        self.checked("dw.nc")
        self.m.command("run", lift=10)
        self.assertIsNotNone(self.m.job, self.last())
        k = next(i for i, c in enumerate(self.m.job["cmds"]) if c.get("dwell_s"))
        self.assertTrue(self.ticks(lambda: self.m.job is not None and self.m.job["sent"] >= k, 30), self.last())
        time.sleep(0.2)
        self.m.tick()
        self.assertEqual(self.m.job["sent"], k, "команда после G4 ушла до паузы")
        self.assertTrue(self.ticks(lambda: self.m.job is None, 30), self.last())

    def test_air_run_with_arcs(self):
        self.checked("arc.nc")
        self.m.command("run", lift=10)
        self.assertIsNotNone(self.m.job, self.last())
        self.assertTrue(self.ticks(lambda: self.m.job is None), self.last())
        self.assertIn("Прогон в воздухе завершён", self.last())
        kinds = [k for k, _cid, _r in self.arm.queued]
        self.assertGreaterEqual(kinds.count("C"), 4)
        ids = [cid for _k, cid, _r in self.arm.queued]
        self.assertEqual(ids, list(range(1, len(ids) + 1)))
        self.assertEqual([round(v) for v in self.arm.p[:3]], [100, 0, 15])

    def test_small_controller_queue(self):
        self.arm.queue_max = 3
        self.checked("arc.nc")
        self.m.command("run", lift=10)
        self.assertTrue(self.ticks(lambda: self.m.job is None), self.last())
        ids = [cid for _k, cid, _r in self.arm.queued]
        self.assertEqual(ids, list(range(1, len(ids) + 1)))

    def test_pause_and_resume(self):
        self.checked("sq.nc")
        self.m.command("run", lift=10)
        self.assertTrue(self.ticks(lambda: (self.m.snapshot()["run"] or {}).get("done", 0) >= 4, 30))
        self.m.command("pause")
        self.assertTrue(self.arm.held)
        here = self.arm.p[:3].copy()
        self.ticks(lambda: False, 0.3)
        self.assertLess(float(np.linalg.norm(self.arm.p[:3] - here)), 1e-6)
        self.m.command("resume")
        self.assertTrue(self.ticks(lambda: self.m.job is None), self.last())
        self.assertIn("Прогон в воздухе завершён", self.last())

    def test_spindle_prompt(self):
        self.checked("sp.nc")
        self.m.command("run", lift=0)
        self.assertTrue(self.ticks(lambda: (self.m.snapshot()["run"] or {}).get("paused"), 30), self.last())
        self.assertIn("включите шпиндель", self.m.snapshot()["run"]["prompt"])
        self.m.command("resume")
        self.assertTrue(self.ticks(lambda: self.m.job is None), self.last())
        self.assertIn("Программа выполнена", self.last())

    def test_stop(self):
        self.checked("sq.nc")
        self.m.command("run", lift=10)
        self.assertTrue(self.ticks(lambda: (self.m.snapshot()["run"] or {}).get("done", 0) >= 2, 30))
        self.m.command("stop")
        self.assertIsNone(self.m.job)
        self.assertEqual(self.arm.queue, [])
        self.assertIn("программа прервана", self.last())

    def test_remaining_time(self):
        from rawshan.processes.milling import machine as M
        plan = M._plan_times([dict(length=10, speed=5), dict(length=30, speed=10), dict(length=40, speed=20)])
        self.assertEqual(plan, [0.0, 2.0, 5.0, 7.0])
        job = dict(plan=plan, cur=1, t_move=1.0)
        self.assertEqual(M._remaining(job)["remaining_s"], 5)               # мало пройдено -- по плану
        self.assertIsNone(M._remaining(job)["slow"])
        job = dict(plan=[0.0, 10.0, 40.0], cur=1, t_move=30.0)               # рука в 3 раза медленнее плана
        r = M._remaining(job)
        self.assertEqual((r["remaining_s"], r["slow"], r["plan_pct"]), (90, 3.0, 25.0))
        self.checked("sq.nc")
        self.m.command("run", lift=10)
        self.m.tick()
        self.assertIn("remaining_s", self.m.snapshot()["run"])
        self.m.command("stop")

    def test_remaining_time_follows_the_slider_and_the_last_minute(self):
        """04.12: 6000 команд из 7000, а «осталось полчаса» -- средняя с начала программы помнила 30 %."""
        from rawshan.processes.milling import machine as M
        job = dict(plan=[float(t) for t in range(0, 1001)], cur=0, t_move=0.0)
        for sec in range(1, 301):                       # 300 с при 30 %: по плану 0,3 с за секунду
            job["t_move"], job["cur"] = float(sec), int(sec * 0.3)
            M._remaining_tick(job, 30)
        self.assertAlmostEqual(M._remaining(job, 30)["slow"], 1.0, places=1)
        for sec in range(301, 401):                     # ползунок 100 %: по плану 1 с за секунду
            job["t_move"], job["cur"] = float(sec), 90 + (sec - 300)
            M._remaining_tick(job, 100)
        r = M._remaining(job, 100)
        self.assertAlmostEqual(r["slow"], 1.0, places=1)
        self.assertAlmostEqual(r["remaining_s"], 1000 - 190, delta=20)     # не (1000-190) x 3,3
        self.assertAlmostEqual(M._remaining(job, 50)["remaining_s"], 2 * (1000 - 190), delta=40)

    def test_plan_counts_the_run_up_on_short_segments(self):
        from rawshan.processes.milling import machine as M
        short = M._plan_times([dict(length=0.2, speed=30)] * 100, acc=2500)[-1]
        self.assertAlmostEqual(short, 100 * 2 * (0.2 / 2500) ** 0.5, places=3)   # 1,8 с, а не 0,67
        self.assertAlmostEqual(M._plan_times([dict(length=300, speed=30)], acc=2500)[-1], 10.0, places=3)

    def test_servo_mode_runs_the_program_as_a_stream(self):
        """Поток (ServoEsJ, servo.py): та же программа, суставы точками через 10 мс, без очереди MoveL;
        перед M3 -- остановка с просьбой, «Продолжить» -- следующий кусок."""
        self.checked("sp.nc")
        self.m.command("mode", mode="servo")
        self.assertEqual(self.m.snapshot()["mode"], "servo")
        self.m.command("run", lift=0)              # в воздухе (lift > 0) просьбы про шпиндель нет -- stream.build
        self.assertIsNotNone(self.m.job.get("servo"))
        self.assertTrue(self.ticks(lambda: self.m.job is not None and self.m.job["paused"], 30), self.last())
        self.assertIn("шпиндель", self.m.job["prompt"])
        self.m.command("resume")
        self.assertTrue(self.ticks(lambda: self.m.job is None, 60), self.last())
        self.assertEqual(self.arm.queued, [])                              # ни одной MoveL / MoveC
        self.assertGreater(len(self.arm.servo_log), 100)
        self.assertIn("выполнен", self.last())

    def test_servo_rejection_does_not_suggest_resume(self):
        def reject(points):
            raise RuntimeError("PushServoEsJ failed: code=20007")

        self.checked("sq.nc")
        self.m.command("mode", mode="servo")
        self.arm.servo_push = reject
        self.m.command("run", lift=10)
        self.assertTrue(self.ticks(lambda: self.m.job is None, 30), self.last())
        self.assertIsNone(self.m.resume_at)
        self.assertIn("20007", self.last())
        self.assertNotIn("Продолжить можно", self.last())

    def test_servo_40072_preserves_rejection_without_resending(self):
        pushes = []
        def reject(points):
            pushes.append(points)
            raise RuntimeError("PushServoEsJ failed: code=40072")
        self.checked("sq.nc")
        self.m.command("mode", mode="servo")
        self.arm.servo_state_before = ["0","0","0"]
        self.arm.servo_push = reject
        self.m.command("run", lift=10)
        self.assertTrue(self.ticks(lambda: self.m.job is None, 5))
        self.assertEqual(len(pushes), 1)
        error = self.m.snapshot()["last_servo_error"]
        self.assertEqual((error["code"], error["chunk"], error["first_index"]), (40072, 1, 0))
        self.assertEqual(error["size"], len(pushes[0]))
        self.assertEqual(error["first_joints"], pushes[0][0])
        self.assertEqual(error["state_before"], ["0","0","0"])
        self.assertIsNone(self.m.resume_at)

        self.assertFalse(error["started"])
        self.assertIsNone(self.m.check)
        with self.assertRaisesRegex(RuntimeError, "Проверить"):
            self.m.run(lift=10)

    def test_servo_rejection_after_first_packet_is_final(self):
        real, sizes = self.arm.servo_push, []

        def accept_one(points):
            sizes.append(len(points))
            if len(sizes) > 1:
                raise RuntimeError("PushServoEsJ failed: code=20007")
            return real(points)

        self.arm.servo_count_verified = True
        self.arm.servo_push = accept_one
        self.checked("sq.nc")
        self.m.command("mode", mode="servo")
        self.m.command("run", lift=10)
        self.assertTrue(self.ticks(lambda: self.m.job is None, 5), self.last())
        self.assertEqual(sizes, [25, 25])
        self.assertIn("20007", self.last())
        self.assertIsNone(self.m.resume_at)

    def test_servo_long_batch_is_split(self):
        """Контроллер не разбирает длинную PushServoEsJ (20007): пачка уменьшается, поток едет дальше."""
        real, sizes = self.arm.servo_push, []

        def picky(joints_list):
            sizes.append(len(joints_list))
            if len(joints_list) > 6:
                raise RuntimeError("PushServoEsJ failed: code=20007 (Command format error)")
            return real(joints_list)
        self.arm.servo_count_verified = True
        self.arm.servo_push = picky
        self.checked("sq.nc")
        self.m.command("mode", mode="servo")
        # Model the actual 50 ms service cadence. The prefill adds time to this minute-long job.
        from unittest.mock import patch
        from experiments.milling.servo_cycle_sim import Clock, M, sim
        clock = Clock()
        clock.now = time.monotonic()
        with patch.object(M, "time", clock), patch.object(sim, "time", clock):
            self.m.command("run", lift=10)
            for _ in range(1600):
                clock.sleep(.05)
                self.m.tick()
                if not self.m.job:
                    break
            self.assertIsNone(self.m.job, self.last(8))
        self.assertIn("Прогон в воздухе завершён", self.last(3))
        self.assertEqual(max(s for s in sizes[2:]), 6)              # 25 -> 12 -> 6
        self.assertIn("шлю по 6", " | ".join(t for _l, t in self.log))

    def test_servo_pause_is_a_stop_with_continue_from_the_line(self):
        self.checked("sq.nc")
        self.m.command("mode", mode="servo")
        self.m.command("run", lift=10)
        self.assertTrue(self.ticks(lambda: len(self.arm.servo_log) > 0, 30), self.last())
        self.m.command("pause")
        self.assertIsNone(self.m.job)
        self.assertIsNotNone(self.m.resume_at)

    def test_continue_from_the_stop_line(self):
        self.checked("sp.nc")
        self.m.command("run", lift=0)
        self.assertTrue(self.ticks(lambda: (self.m.snapshot()["run"] or {}).get("paused"), 30), self.last())
        self.m.command("resume")                                  # шпиндель «включён»
        self.assertTrue(self.ticks(lambda: (self.m.snapshot()["run"] or {}).get("line", 0) >= 6, 30), self.last())
        self.m.command("stop")
        at = self.m.snapshot()["resume_at"]
        self.assertEqual(at["program"], "sp.nc")
        self.assertGreaterEqual(at["line"], 5)
        self.assertIn(f"со строки {at['line']}", self.last())
        self.arm.queued.clear()
        self.m.command("run", lift=0, from_line=at["line"])
        self.assertIsNone(self.m.snapshot()["resume_at"])
        self.assertTrue(self.ticks(lambda: (self.m.snapshot()["run"] or {}).get("paused"), 30), self.last())
        self.assertIn(f"продолжение со строки {at['line']}", self.m.snapshot()["run"]["prompt"])
        self.m.command("resume")
        self.assertTrue(self.ticks(lambda: self.m.job is None), self.last())
        self.assertIn("Программа выполнена", self.last())
        with self.assertRaises(RuntimeError):
            self.m.command("run", lift=0, from_line=99)

    # --- наклон фрезы ------------------------------------------------------------------------------
    def test_tilt_math(self):
        from rawshan.processes.milling import check as C
        ucs = [50, 0, 0, 0, 0, 30]
        for a, b in ((0, 0), (20, 0), (0, -30), (15, 25), (-45, 45)):
            got = C.tilt_of(ucs, C.tool_rpy(ucs, (180, 0, 0), (a, b)))
            self.assertAlmostEqual(got[0], a, places=6)
            self.assertAlmostEqual(got[1], b, places=6)
        steps = C.rotate_steps((180, 0, 0), C.tool_rpy(ucs, (180, 0, 0), (20, 0)), 1.0)
        self.assertIn(len(steps), (20, 21))                     # по градусу (+1 на округление)

    def test_air_run_despite_red_needs_force(self):
        self.checked("sq.nc")
        self.m.check = dict(self.m.check, worst="bad", counts=dict(ok=0, warn=0, bad=1))
        with self.assertRaises(RuntimeError):
            self.m.command("run", lift=10)
        with self.assertRaises(RuntimeError):
            self.m.command("run", lift=0, force=1)                 # настоящий «Старт» -- никогда
        self.m.command("run", lift=10, force=1)
        self.assertIsNotNone(self.m.job)
        self.assertIn("НЕСМОТРЯ", self.last(3))
        self.m.command("stop")

    def test_lerp_turns_the_short_way(self):
        from rawshan.scan import scan_region as SR
        a = (0, 0, 0, 92.6, -82.0, -82.5)
        b = (10, 0, 0, 180.0, -75.0, 0.0)
        whole = SR.rotation_diff_deg(a, b)
        for t in (0.25, 0.5, 0.75):
            p = SR._lerp_pose(a, b, t)
            self.assertAlmostEqual(SR.rotation_diff_deg(a, p), whole * t, places=4)
            self.assertAlmostEqual(SR.rotation_diff_deg(p, b), whole * (1 - t), places=4)
        self.assertEqual(SR._lerp_pose(a, (5, 5, 5, *a[3:]), 0.5)[3:], a[3:])   # та же ориентация -- те же углы

    # --- UCS «по фрезе» -------------------------------------------------------------------------------
    def tool_ucs(self, rpy, p1, p2, p3=None):
        from rawshan.processes.milling import ucs as U
        if p3 is None:                                          # +Y по правилу правой руки: Z (против фрезы) x X
            z = -self.m._cutter_dir(rpy)
            p3 = np.asarray(p1) + 100.0 * np.cross(z, np.subtract(p2, p1)) / np.linalg.norm(np.subtract(p2, p1))
        for n, p in ((1, p1), (2, p2), (3, p3)):
            self.arm.p[:3] = p
            self.arm.p[3:] = rpy
            self.m.tick()
            self.m.command("ucs_point", n=n)
        self.m.command("ucs_tool")

    def test_ucs_from_the_cutter_needs_y_on_the_right_side(self):
        rpy = (180.0, 0.0, 0.0)                                  # фреза вниз: Z вверх, X по +X базы -> +Y по +Y базы
        p1 = np.array([400.0, 0.0, 100.0])
        with self.assertRaises(RuntimeError) as e:
            self.tool_ucs(rpy, p1, p1 + [150.0, 0, 0], p1 + [0, -100.0, 0])
        self.assertIn("не с той стороны", str(e.exception))
        self.tool_ucs(rpy, p1, p1 + [150.0, 0, 0], p1 + [10.0, 100.0, 0])   # край чуть косой -- предупреждение
        self.assertEqual(self.m.snapshot()["ucs_mode"], "tool")
        self.assertIn("не под прямым углом", self.last(3))

    def test_ucs_from_the_cutter_horizontal_tool(self):
        from rawshan.processes.milling import ucs as U
        rpy = (92.6, -82.0, -82.5)                              # фреза почти горизонтально (вертикальная деталь)
        fz = U.rot(*rpy)[:, 2]
        side = np.cross(fz, [0, 0, 1.0])
        p1 = np.array([500.0, 100.0, 300.0])
        self.tool_ucs(rpy, p1, p1 + 150 * side / np.linalg.norm(side))
        u = self.m.ucs
        np.testing.assert_allclose(U.rot(*u[3:6])[:, 2], -fz, atol=1e-4)          # Z против фрезы
        self.assertEqual(self.m.snapshot()["ucs_mode"], "tool")
        np.testing.assert_allclose(U.to_ucs(u, self.m.points[0]), [0, 0, 0], atol=1e-3)
        self.assertEqual(self.m._tool_rpy(self.arm.p), tuple(self.m.fixed_rpy))   # программа -- с углом нуля
        self.m.command("ucs_save", ucs="стена")
        self.m.fixed_rpy = None
        self.m.command("ucs_load", ucs="стена")
        self.assertIsNotNone(self.m.fixed_rpy)

    def test_ucs_from_the_cutter_on_a_bracket(self):
        from rawshan.processes.milling import ucs as U
        self.m.command("tool_axis", ax=0, ay=90)                 # фреза по X фланца
        rpy = (180.0, 0.0, 0.0)
        p1 = np.array([400.0, 0.0, 200.0])
        fx_ = U.rot(*rpy)[:, 0]
        self.tool_ucs(rpy, p1, p1 + [0, 120.0, 0])
        np.testing.assert_allclose(U.rot(*self.m.ucs[3:6])[:, 2], -fx_, atol=1e-6)

    def test_ucs_from_the_cutter_runs_with_fixed_angle(self):
        rpy = (170.0, 5.0, 30.0)
        p1 = np.array([450.0, 50.0, 100.0])
        self.tool_ucs(rpy, p1, p1 + [100.0, 10.0, 0.0])
        self.m.command("program", program="sq.nc")
        self.m.command("check")
        self.assertTrue(self.ticks(lambda: self.m.check is not None, 30), self.last())
        self.m.command("run", lift=10)
        for cmd in self.m.job["cmds"]:
            np.testing.assert_allclose(cmd["to"][3:6], rpy, atol=1e-3)
        self.m.command("stop")

    def test_tool_axis_from_a_cutter_pointing_down(self):
        rpy = (92.6, -82.0, -82.5)                              # фланец горизонтально, фреза на кронштейне -- вниз
        self.arm.p[3:] = rpy
        self.m.tick()
        self.m.command("tool_axis_down")
        np.testing.assert_allclose(self.m._cutter_dir(rpy), [0, 0, -1], atol=1e-3)
        p1 = np.array([500.0, 100.0, 50.0])
        self.tool_ucs(rpy, p1, p1 + [104.0, 0, 0], p1 + [0, 125.0, 0])   # как у пользователя: 10.4 и 12.5 см по базе
        from rawshan.processes.milling import ucs as U
        np.testing.assert_allclose(U.rot(*self.m.ucs[3:6])[:, 2], [0, 0, 1], atol=1e-3)

    def test_align_down(self):
        rpy = (92.6, -82.0, -82.5)
        self.arm.p[3:] = rpy
        self.m.tick()
        self.m.command("tool_axis_down")                         # ось взята при этой позе
        self.arm.p[:3] = (500, 100, 200)
        self.arm.p[3:] = (95.0, -80.0, -84.0)                    # фрезу чуть сбили
        self.m.tick()
        self.assertGreater(self.m.snapshot()["live"]["down_deg"], 1.0)
        self.m.command("align_down")
        self.assertTrue(self.ticks(lambda: self.m.job is None, 30), self.last())
        self.assertIn("выровнена", self.last(2))
        self.assertLess(self.m.snapshot()["live"]["down_deg"], 0.05)
        self.arm.p[3:] = (180.0, 0.0, 0.0)                       # фреза на кронштейне смотрит вбок -- далеко
        self.m.tick()
        with self.assertRaises(RuntimeError):
            self.m.command("align_down")

    def test_ucs_plane_through_the_touches(self):
        """2026-12-03: картон в конце поля (X 294) на 2.9 мм ниже, чем у нуля -- плоскость XY по касаниям."""
        from rawshan.processes.milling import ucs as U
        rpy = (180.0, 0.0, 0.0)                                  # фреза вертикально вниз
        p1 = np.array([500.0, 100.0, 50.0])
        p2, p3 = p1 + [294.0, 0.0, -2.9], p1 + [0.0, 50.0, -0.2]
        self.tool_ucs(rpy, p1, p2, p3)
        u = self.m.ucs
        np.testing.assert_allclose(U.to_ucs(u, p2)[1:], [0, 0], atol=1e-3)    # точка 2 -- на оси X, Z = 0
        self.assertAlmostEqual(U.to_ucs(u, p3)[2], 0.0, places=3)              # точка 3 -- в плоскости
        np.testing.assert_allclose(U.from_ucs(u, (294.0, 0, -1.0))[2], 50 - 2.9 - 1.0, atol=0.01)   # глубина 1 мм там
        self.assertAlmostEqual(self.m.snapshot()["tool_to_part_deg"], 0.61, delta=0.02)   # 0.57° по X и 0.23° по Y
        self.assertEqual(self.m._tool_rpy(self.arm.p), tuple(self.m.fixed_rpy))   # фреза -- как в нуле

    def test_ucs_points_on_one_line(self):
        rpy = (180.0, 0.0, 0.0)
        p1 = np.array([500.0, 100.0, 50.0])
        with self.assertRaises(RuntimeError) as e:
            self.tool_ucs(rpy, p1, p1 + [200.0, 0, 0], p1 + [100.0, 1.0, 0])
        self.assertIn("одной прямой", str(e.exception))

    def test_limits_follow_the_controller(self):
        self.assertEqual(self.m.limits_range["feed"], [1.0, 200.0])                # поддельная рука: 250 мм/с
        self.m.command("limits", feed=120, blend=0.8, merge=0.1)
        self.assertEqual((self.m.limits_run["feed"], self.m.limits_run["blend"], self.m.limits_run["merge"]), (120.0, 0.8, 0.1))
        self.m.lin_vmax = 100.0
        with self.assertRaises(RuntimeError) as e:
            self.m.command("limits", feed=120)
        self.assertIn("предел контроллера", str(e.exception))
        with self.assertRaises(RuntimeError):
            self.m.command("limits", acc=3000)                                      # больше 2500

    def test_fourth_point_corrects_twist(self):
        """Дальний угол на 1.2 мм ниже плоскости трёх точек: программа идёт через все четыре угла."""
        from rawshan.processes.milling import ucs as U
        rpy = (180.0, 0.0, 0.0)
        p1 = np.array([500.0, 100.0, 50.0])
        self.tool_ucs(rpy, p1, p1 + [300.0, 0, 0], p1 + [0, 50.0, 0])
        self.arm.p[:3] = p1 + [300.0, 50.0, -1.2]
        self.m.tick()
        self.m.command("ucs_point", n=4)
        self.m.command("ucs_tool")
        snap = self.m.snapshot()
        self.assertAlmostEqual(snap["twist"]["z4"], -1.2, places=3)
        self.assertAlmostEqual(snap["live"]["prog"][2], 0.0, places=2)                 # в углу 4 -- Z0 детали
        from rawshan.processes.milling import gcode as G
        from rawshan.processes.milling import stream as S
        prog = G.parse("G21 G90\nG0 X0 Y0 Z5\nG1 Z-1 F600\nG1 X300 Y50\nM30\n")
        cmds, _ = S.build(prog, self.m.ucs, self.m.zero, self.m.fixed_rpy, (0, 0, 0), p1 + [0, 0, 20], 0.0,
                          zcorr=self.m._zcorr())
        self.assertAlmostEqual(cmds[-1]["to"][2], 50.0 - 1.2 - 1.0, places=2)           # глубина 1 мм от поверхности
        self.m.command("ucs_save", ucs="перекос")
        self.m.command("ucs_point_clear", n=4)
        self.m.command("ucs_tool")
        self.assertIsNone(self.m.twist)                                                  # без точки 4 -- без поправки
        self.m.command("ucs_load", ucs="перекос")
        self.assertIsNotNone(self.m.twist)                                               # сохранённый -- с ней

    def test_fourth_point_near_an_edge_blocks_the_ucs(self):
        rpy = (180.0, 0.0, 0.0)
        p1 = np.array([500.0, 100.0, 50.0])
        self.tool_ucs(rpy, p1, p1 + [300.0, 0, 0], p1 + [0, 50.0, 0])
        self.arm.p[:3] = p1 + [300.0, 5.0, -1.0]                                        # у края 0→2
        self.m.tick()
        self.m.command("ucs_point", n=4)
        with self.assertRaisesRegex(RuntimeError, "Точка 4"):
            self.m.command("ucs_tool")
        self.assertIsNone(self.m.twist)
        self.assertIsNone(self.m.ucs)

    def wall(self, dx=12):
        # Cutter points along +X base. +Z of this wall is -X base, +Y is vertical.
        for n, point in enumerate(((500, 0, 100), (500, -100, 100), (500, 0, 180),
                                   (500 - dx, -100, 180)), 1):
            self.arm.p[:] = (*point, 0, 90, 0)
            self.m.ucs_point(n)
        self.m.ucs_tool()
        self.m.open_program("sq.nc")
        self.m.start_check()
        self.assertTrue(self.ticks(lambda: self.m.check is not None, 3), self.last())

    def test_wall_return_from_fourth_point(self):
        for dx in (12, -12, 0):
            with self.subTest(dx=dx):
                self.wall(dx)
                self.m.run()
                cmds = self.m.job["cmds"]
                a, b = cmds[:2]
                self.assertEqual([a["approach"], b["approach"]], ["отход", "переход"])
                self.assertEqual(a["radius"], 0)
                self.assertEqual(b["radius"], 0)
                x = 500 - max(0, dx) - 10
                np.testing.assert_allclose(a["to"][:3], (x, -100, 180))
                np.testing.assert_allclose(b["to"][:3], (x, 0, 100))
                self.assertEqual(cmds[2]["to"][0], 495)
                self.m.tick()
                self.assertEqual(len(self.arm.queued), 1)
                self.m.stop()
                self.arm.queued.clear()

    def test_refused_speed_does_not_start_queue(self):
        from unittest.mock import patch
        self.wall(0.)
        with patch.object(self.m, "_set_override", return_value=False):
            with self.assertRaisesRegex(RuntimeError, "не подтвердил скорость"):
                self.m.run()
        self.assertIsNone(self.m.job)
        self.assertFalse(self.arm.queued)

    def test_empty_queue_is_not_proof_of_arrival(self):
        for at_end in (True, False):
            with self.subTest(at_end=at_end):
                self.wall(0.)
                self.m.run()
                job = self.m.job
                sent = len(job["cmds"]) - (0 if at_end else 1)
                job.update(sent=sent, t_last=-10)
                self.m.tick()
                self.assertIsNone(self.m.job)
                self.assertIsNone(self.m.check)
                self.assertIsNone(self.m.resume_at)
                self.assertEqual(job["sent"], sent)
                self.assertIn("не подтверждён", self.last(1))

    def test_moved_during_spindle_pause_cannot_resume_queue(self):
        self.wall(0.)
        self.m.run()
        self.m.job.update(paused=True, pause_k=0, sent=0)
        self.arm.p[0] += 2
        with self.assertRaisesRegex(RuntimeError, "не подтверждён"):
            self.m.resume()
        self.assertIsNone(self.m.job)
        self.assertIsNone(self.m.check)
        self.assertIsNone(self.m.resume_at)

    def test_nonfinite_feedback_invalidates_queue_and_live_pose(self):
        self.wall(0.)
        self.m.run()
        self.arm.p[2] = float("nan")
        with self.assertRaisesRegex(RuntimeError, "некорректную позу"):
            self.m.tick()
        self.assertIsNone(self.m.job)
        self.assertIsNone(self.m.check)
        self.assertIsNone(self.m.snapshot()["live"])

    def test_wall_does_not_cross_after_a_failed_retract(self):
        self.wall()
        self.m.run()
        self.m.tick()
        self.arm.stop()  # controller reports idle without reaching its target
        self.m.job["t_last"] -= 1
        self.m.tick()
        self.assertIsNone(self.m.job)
        self.assertEqual(len(self.arm.queued), 1)
        self.assertIn("не подтверждён", self.last())

    def test_wall_check_includes_retraction(self):
        normal_ik = self.arm.inverse_kin
        self.arm.inverse_kin = lambda p, *a: None if p[0] < 480 and p[1] < -99 else normal_ik(p, *a)
        self.wall()
        self.assertEqual(self.m.check["worst"], "bad")
        self.assertIn("отход", self.m.check["issues"][0][1])
        with self.assertRaises(RuntimeError):
            self.m.run()
        self.assertFalse(self.arm.queued)

    def test_wall_servo_splits_approach(self):
        self.wall()
        self.m.set_mode("servo")
        self.m.run(lift=10)
        chunks = self.m.job["servo"]["chunks"]
        np.testing.assert_allclose(chunks[0]["poses"][:, 1:3], np.tile([-100, 180], (len(chunks[0]["poses"]), 1)))
        np.testing.assert_allclose(chunks[1]["poses"][:, 0], 468)
        np.testing.assert_allclose(chunks[1]["poses"][-1, :3], (468, 0, 100))
        self.m.stop()

    def test_wall_resume_returns_to_line_at_clearance(self):
        self.wall()
        self.m.run(from_line=5)
        a, b, down = self.m.job["cmds"][:3]
        self.assertEqual([c["approach"] for c in (a, b, down)], ["отход", "переход", "подвод"])
        self.assertEqual(a["to"][0], b["to"][0])
        self.assertGreater(down["to"][0], b["to"][0])
        self.m.stop()

    def test_wall_cannot_keep_a_previous_ucs_after_retouch(self):
        self.wall()
        self.m.ucs_save("wall")
        self.arm.p[0] += 3
        self.m.ucs_point(4)
        self.assertIsNone(self.m.ucs)
        self.assertIsNone(self.m.check)
        with self.assertRaises(RuntimeError):
            self.m.run()
        self.m.ucs_load("wall")
        self.assertEqual(self.m.points[3][0], 488)
        self.m.ucs_point(1)
        self.assertEqual(self.m.points[1:], [None] * 3)

    def test_wall_wrong_axis_and_rotation_are_blocked(self):
        self.wall()
        self.arm.p[3] = 5
        with self.assertRaisesRegex(RuntimeError, "Поворот"):
            self.m.run()
        self.m.ucs_point(4)
        with self.assertRaisesRegex(RuntimeError, "Поворот"):
            self.m.ucs_tool()
        self.wall()
        self.m.set_tool_axis(0, 90)
        with self.assertRaisesRegex(RuntimeError, "нормаль"):
            self.m.ucs_tool()
        self.assertIsNone(self.m.ucs)

    def test_file_replaced_after_check(self):
        self.wall()
        P.save("sq.nc", "G0 Z20\nG1 X100 F300")
        with self.assertRaisesRegex(RuntimeError, "изменён"):
            self.m.run()
        self.assertIsNone(self.m.check)

    def test_file_replaced_during_check_cannot_publish_old_result(self):
        self.wall()
        self.m.start_check()
        P.save("sq.nc", ARCS)
        self.m.tick()
        self.assertIsNone(self.m._check_job)
        self.assertIsNone(self.m.check)
        self.assertIn("повторите проверку", self.last(1))

    def test_frame_change_after_check_is_blocked(self):
        self.wall()
        self.arm.read_cur_ucs = lambda: (10, 0, 0, 90, 0, 0)
        with self.assertRaisesRegex(RuntimeError, "ненулевой UCS"):
            self.m.run()
        self.assertFalse(self.arm.queued)

    def test_part_frame_on_a_wall(self):
        self.arm.p[:3] = (500, 0, 300)
        self.arm.p[3:] = (0.0, 90.0, 0.0)                         # фреза (ось фланца) смотрит в стену по +X базы
        self.m.tick()
        with self.assertRaises(RuntimeError):
            self.m.jog_axes()                                     # ни UCS, ни осей по фрезе
        self.m.command("part_frame")
        r = self.m.jog_axes(self.m.pose)
        np.testing.assert_allclose(r[:, 2], [-1, 0, 0], atol=1e-6)    # Z -- от стены
        np.testing.assert_allclose(r[:, 0], [0, -1, 0], atol=1e-6)    # X -- вправо, если смотреть со стороны робота
        np.testing.assert_allclose(r[:, 1], [0, 0, 1], atol=1e-6)     # Y -- вверх
        self.assertAlmostEqual(float(np.linalg.det(r)), 1.0, places=6)
        self.assertEqual(self.m.snapshot()["part_axes"]["kind"], "wall")
        self.arm.p[3:] = (0.0, 89.0, 0.0)                         # фрезу повернули
        self.m.tick()
        with self.assertRaises(RuntimeError):
            self.m.jog_axes(self.m.pose)
        self.m.command("tool_axis", ax=0, ay=0)                   # ось фрезы сменили -- оси по фрезе сброшены
        self.assertIsNone(self.m.part_axes)

    def test_part_frame_on_a_table(self):
        self.arm.p[:3] = (500, 0, 100)
        self.arm.p[3:] = (180.0, 0, 0)                            # фреза вниз
        self.m.tick()
        self.m.command("part_frame")
        r = self.m.jog_axes(self.m.pose)
        np.testing.assert_allclose(r, np.eye(3), atol=1e-6)
        self.assertEqual(self.m.part_axes["kind"], "table")
        self.teach()                                              # UCS задана -- джойстик по ней
        np.testing.assert_allclose(self.m.jog_axes(), np.eye(3), atol=1e-3)

    def test_tool_axis_from_wall_touches(self):
        self.m.command("tool_axis", ax=90, ay=0)                  # ось фрезы записана неверно
        for n, xyz in ((1, (900, 0, 900)), (2, (900, -150, 900)), (3, (900, 0, 1050))):
            self.arm.p[:3] = xyz                                  # стена X = 900, робот со стороны X < 900
            self.arm.p[3:] = (0.0, 90.0, 0.0)                     # фланец Z -- в стену (+X базы)
            self.m.tick()
            self.m.command("ucs_point", n=n)
        with self.assertRaises(RuntimeError):
            self.m.command("ucs_tool")                            # с неверной осью -- отказ
        self.m.command("tool_axis_from_points")
        np.testing.assert_allclose(self.m._cutter_dir((0.0, 90.0, 0.0)), [1, 0, 0], atol=1e-3)
        self.assertIsNotNone(self.m.ucs, self.last())
        from rawshan.processes.milling import ucs as U
        np.testing.assert_allclose(U.rot(*self.m.ucs[3:6])[:, 2], [-1, 0, 0], atol=1e-3)   # Z -- от стены
        self.assertLess(self.m.tool_to_part_deg, 0.1)

    def test_tool_axis_from_table_touches(self):
        self.m.command("tool_axis", ax=90, ay=0)
        with self.assertRaises(RuntimeError):
            self.teach()                                          # с неверной осью UCS не считается
        self.assertIsNone(self.m.ucs)
        self.m.command("tool_axis_from_points")
        np.testing.assert_allclose(self.m._cutter_dir((180.0, 0, 0)), [0, 0, -1], atol=1e-3)
        self.assertIsNotNone(self.m.ucs)

    def _wall_point1(self):
        self.m.command("tool_axis", ax=0, ay=0)                   # фреза = ось фланца
        self.m._store["tool_axis_src"] = "touches"                # как будто взята по касаниям
        self.arm.p[:3] = (900, 0, 900)                            # стена X = 900 перед роботом
        self.arm.p[3:] = (0.0, 90.0, 0.0)                         # фреза в стену (+X базы)
        self.m.tick()
        self.m.command("part_frame")
        self.m.command("ucs_point", n=1)

    def test_wall_bracket_rejects_old_table_axis_then_retracts(self):
        self.m.command("program", program="sq.nc")
        self.arm.p[:] = (671.443, 271.03, 895.046, 92.055, -.438, 178.28)
        self.m.tick()
        self.m.set_tool_axis(87.94, -.44)                         # старая ось «над столом» -- у стены неверна
        self.m.command("part_frame")
        self.assertEqual(self.m.part_axes["kind"], "table")       # по неверной оси стена выглядит столом ...
        self.m.command("ucs_point", n=1)
        with self.assertRaisesRegex(RuntimeError, "не взята по касаниям"):
            self.m.command("ucs_goto", n=2)                       # ... поэтому подвоз по ней запрещён
        self.assertIsNone(self.m.job)
        self.assertFalse(self.arm.queued)
        self.m.set_tool_axis(-66.46, -87.89)
        self.m._store["tool_axis_src"] = "touches"                # ось по касаниям на этой стене
        self.m.command("part_frame")
        self.m.command("ucs_point", n=1)
        self.m.command("ucs_goto", n=2)
        start = np.array(self.arm.p[:3])
        first = self.m.job["cmds"][0]
        np.testing.assert_allclose(np.subtract(first["to"][:3], start), [-9.996, .141, -.256], atol=.002)
        self.m.tick()
        self.assertEqual(self.m.job["sent"], 1)

    def test_goto_retracts_from_current_position_above_point_one(self):
        self.m.command("program", program="sq.nc")
        self._wall_point1()
        self.arm.p[0] -= 12
        self.m.command("ucs_goto", n=2)
        self.assertEqual(self.m.job["cmds"][0]["to"][:3], (878, 0, 900))

    def test_ucs_targets_from_the_program(self):
        self.m.command("program", program="sq.nc")               # резание X 0..50, Y 0..30
        t = self.m.ucs_targets()
        self.assertTrue(t["ok"], t)
        self.assertEqual(t["pts"], {2: [53.0, 0.0], 3: [0.0, 33.0], 4: [53.0, 33.0]})
        P.save("mid.nc", "G21 G90\nG0 Z5\nG0 X-20 Y-10\nG1 Z-1 F600\nG1 X20\nG0 Z5\nM30\n")
        self.m.command("program", program="mid.nc")               # ноль в середине рисунка -- вручную
        self.assertFalse(self.m.ucs_targets()["ok"])

    @patch("rawshan.processes.milling.wrist.J6_START_BLOCK", True)   # запрет выключен по умолчанию (2026-12-15)
    def test_ucs_j6_at_limit_is_reported_before_any_approach(self):
        self.m.command("program", program="sq.nc")
        self._wall_point1()
        q = self.arm.read_joint_pose()
        self.arm.read_joint_pose = lambda: (*q[:5], 357.)
        self.m._j6_next = 0
        self.m.tick()
        self.assertTrue(self.m.snapshot()["j6_live"]["blocked"])
        with self.assertRaisesRegex(RuntimeError, "запас 3.00°"):
            self.m.command("ucs_goto", n=2)
        self.assertIsNone(self.m.job)
        self.assertFalse(self.arm.moves or self.arm.queued or self.arm.servo_log)
        self.m.on_disconnect()
        self.assertIsNone(self.m.snapshot()["j6_live"])

    def test_ucs_goto_corners_on_a_wall(self):
        self.m.command("program", program="sq.nc")
        with self.assertRaises(RuntimeError):
            self.m.command("ucs_goto", n=2)                       # нет точки 1
        self._wall_point1()
        for n, want in ((2, (895, -53, 900)), (3, (895, 0, 933)), (4, (895, -53, 933))):
            self.m.command("ucs_goto", n=n)
            self.assertIsNotNone(self.m.job, self.last())
            self.assertTrue(self.ticks(lambda: self.m.job is None, 60), self.last())
            np.testing.assert_allclose(self.arm.p[:3], want, atol=0.05)          # в 5 мм от стены, в углу
            np.testing.assert_allclose(self.arm.p[3:], (0.0, 90.0, 0.0), atol=0.01)   # ориентация точки 1
            self.assertIn(f"Запомнить точку {n}", self.last(2))
            self.arm.p[0] = 900.0                                  # «коснулись» Z− до стены
            self.m.tick()
            self.m.command("ucs_point", n=n)
        self.m.command("tool_axis_from_points")
        self.assertIsNotNone(self.m.ucs, self.last())
        from rawshan.processes.milling import ucs as U
        np.testing.assert_allclose(U.rot(*self.m.ucs[3:6])[:, 0], [0, -1, 0], atol=1e-3)   # X детали -- вправо
        np.testing.assert_allclose(U.rot(*self.m.ucs[3:6])[:, 2], [-1, 0, 0], atol=1e-3)   # Z -- от стены

    def test_ucs_goto_waits_for_retraction(self):
        self.m.command("program", program="sq.nc")
        self._wall_point1()
        self.m.command("ucs_goto", n=2)
        self.m.tick()
        self.assertEqual(self.m.job["sent"], 1)
        self.assertTrue(self.m.job["await_pose"])
        self.arm.stop()
        self.m.job["t_last"] -= 1
        self.m.tick()
        self.assertIsNone(self.m.job)
        self.assertEqual(len(self.arm.queued), 1)
        self.assertIn("не подтверждён", self.last())

    def test_ucs_goto_needs_the_part_axes(self):
        self.m.command("program", program="sq.nc")
        self.arm.p[:3] = (900, 0, 900)
        self.arm.p[3:] = (0.0, 90.0, 0.0)
        self.m.tick()
        self.m.command("ucs_point", n=1)
        with self.assertRaises(RuntimeError) as e:
            self.m.command("ucs_goto", n=2)
        self.assertIn("перпендикулярно детали", str(e.exception))

    def test_unknown_command(self):
        with self.assertRaises(RuntimeError):
            self.m.command("format_disk")


if __name__ == "__main__":
    unittest.main()
