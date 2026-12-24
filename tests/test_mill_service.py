"""Сервис фрезеровщика (apps/mill/service.py) на поддельной руке: подключение, команда, снимок."""
import os
import tempfile
import time
import unittest

import fakes
from apps.mill import service as MS


class MillServiceTest(unittest.TestCase):
    def setUp(self):
        self.arm = fakes.FakeArm()
        self._old = MS.ElfinArm
        MS.ElfinArm = lambda host, port: self.arm        # вместо настоящей руки
        self.svc = MS.MillService(store_file=os.path.join(tempfile.mkdtemp(), "milling.json"))   # не calib робота

    def tearDown(self):
        self.svc.shutdown()
        MS.ElfinArm = self._old

    def wait(self, cond, timeout=3.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if cond(self.svc.snapshot()):
                return True
            time.sleep(0.05)
        return False

    def test_connect_point_disconnect(self):
        self.assertTrue(self.wait(lambda s: s.get("status") == "disconnected"))
        self.svc.command("ucs_point", n=1)                # без подключения -- отказ
        self.assertTrue(self.wait(lambda s: self.said(s, "подключитесь")))
        self.svc.command("connect")
        self.assertTrue(self.wait(lambda s: s["status"] == "ready"), self.svc.snapshot())
        self.arm.p[:3] = (50, 0, 0)
        self.arm.p[3:] = (180.0, 0, 0)
        self.svc.command("ucs_point", n=1)
        self.assertTrue(self.wait(lambda s: self.said(s, "точка 1")))
        self.assertTrue(self.wait(lambda s: s["machine"]["live"] is not None))   # такт читает позу
        self.svc.command("disconnect")
        self.assertTrue(self.wait(lambda s: s["status"] == "disconnected"))

    def connect(self):
        self.svc.command("connect")
        self.assertTrue(self.wait(lambda s: s["status"] == "ready"), self.svc.snapshot())

    def test_level_button_runs_through_service(self):
        """«Параллельно поверхности»: снимок -> подтверждение -> поворот -> контроль; джойстик на это время закрыт."""
        import threading
        from unittest.mock import patch
        import numpy as np
        from apps.mill import level
        n = np.array([0.0349, 0., 0.99939])
        gate = threading.Event()

        def observe(pose, view, w, cancel):
            gate.wait(5.)
            return dict(normal=n / np.linalg.norm(n), point=np.zeros(3), distance=250., share=1., rms=.1)
        phase = lambda p: self.wait(lambda s: s["level"]["phase"] == p, 15.)       # noqa: E731
        with patch.object(level, "observe", observe), patch.object(level.SM, "tip_flange", lambda: np.zeros(3)):
            self.connect()
            self.arm.p[:] = (300., 100., 250., 180., 0., 0.)
            self.svc.command("level_measure")
            self.assertTrue(phase("measure"))
            x = float(self.arm.p[0])
            self.svc.command("jog_step", dir="x+", dist=5, speed=50, frame=0)
            self.assertTrue(self.wait(lambda s: self.said(s, "Дождитесь выравнивания")))
            self.assertEqual(float(self.arm.p[0]), x)
            gate.set()
            self.assertTrue(phase("ready"), self.svc.snapshot()["level"])
            self.assertAlmostEqual(float(self.arm.p[4]), 0., delta=1e-6)
            self.svc.command("level_turn", rev=self.svc.snapshot()["level"]["rev"])
            self.assertTrue(phase("done"), self.svc.snapshot()["level"])
            self.assertLess(self.svc.snapshot()["level"]["deg"], .05)

    def test_jog_hold_moves_and_stops_by_itself(self):
        self.connect()
        x0 = float(self.arm.p[0])
        for _ in range(5):                                  # «держу кнопку» 0,5 с
            self.svc.command("jog", dir="x+", speed=20, frame=0)
            time.sleep(0.1)
        self.assertTrue(self.wait(lambda s: s["jogging"]))
        time.sleep(1.0)                                     # отпустили: сторож SpeedL останавливает
        x1 = float(self.arm.p[0])
        self.assertGreater(x1 - x0, 3.0)
        time.sleep(0.5)
        self.assertAlmostEqual(float(self.arm.p[0]), x1, delta=0.2)
        self.assertTrue(self.wait(lambda s: not s["jogging"]))

    def test_jog_step_and_ucs_axes(self):
        self.connect()
        self.arm.p[:3] = (0, 0, 0)
        self.arm.p[3:] = (180.0, 0, 0)
        self.svc.command("jog_step", dir="z+", dist=10, speed=50, frame=0)
        self.assertTrue(self.wait(lambda s: abs(float(self.arm.p[2]) - 10.0) < 0.01))
        self.svc.command("jog_step", dir="x+", dist=5, frame=1)      # оси детали без UCS -- отказ
        self.assertTrue(self.wait(lambda s: self.said(s, "задайте UCS")))
        self.arm.p[3:] = (0.0, 90.0, 0.0)                            # фреза в стену по +X базы
        self.svc.command("part_frame")
        self.assertTrue(self.wait(lambda s: s["machine"]["part_axes"] is not None))
        y0, x0 = float(self.arm.p[1]), float(self.arm.p[0])
        self.svc.command("jog_step", dir="x+", dist=5, speed=50, frame=1)   # X детали -- вдоль стены, вправо (−Y базы)
        self.assertTrue(self.wait(lambda s: abs(float(self.arm.p[1]) - (y0 - 5.0)) < 0.01))
        self.assertAlmostEqual(float(self.arm.p[0]), x0, delta=0.01)        # к стене не приблизились
        self.svc.command("jog_step", dir="z-", dist=2, speed=50, frame=1)   # Z− -- к стене
        self.assertTrue(self.wait(lambda s: abs(float(self.arm.p[0]) - (x0 + 2.0)) < 0.01))
        self.svc.command("jog", dir="q+", speed=5)                  # неизвестное направление
        self.assertTrue(self.wait(lambda s: self.said(s, "направление джога")))

    def test_stop_cancels_pending_orientation(self):
        self.connect()
        self.svc._orient_arm()
        self.svc.command("stop")
        self.assertTrue(self.wait(lambda s: not self.svc._stopping.is_set()))
        self.assertFalse(self.svc._orient_fix)

    def test_jog_keeps_the_orientation_of_point_1(self):
        self.connect()
        self.arm.p[:3] = (900, 0, 900)
        self.arm.p[3:] = (0.0, 90.0, 0.0)
        self.svc.command("ucs_point", n=1)
        self.assertTrue(self.wait(lambda s: s["machine"]["points"][0] is not None))
        self.arm.p[3:] = (0.0, 89.7, 0.0)                         # SpeedL увёл углы на 0,3°
        self.svc.command("jog_step", dir="y-", dist=5, speed=50, frame=0)
        self.assertTrue(self.wait(lambda s: abs(float(self.arm.p[1]) + 5.0) < 0.01))
        self.assertAlmostEqual(float(self.arm.p[4]), 90.0, places=3)        # шаг вернул углы точки 1
        self.arm.p[3:] = (0.0, 89.8, 0.0)
        self.svc.command("jog", dir="y-", speed=10, frame=0)                # «держать», потом отпустили
        self.svc.command("jog_stop")
        self.assertTrue(self.wait(lambda s: abs(float(self.arm.p[4]) - 90.0) < 1e-3), self.arm.p)
        self.assertTrue(self.wait(lambda s: self.arm.is_motion_done()))
        self.arm.p[3:] = (0.0, 80.0, 0.0)                         # повернули нарочно -- сам не доворачивает
        self.svc.command("jog_step", dir="y-", dist=1, frame=0)
        ok = self.wait(lambda s: self.said(s, "сама не доверну"))
        self.assertTrue(ok, [m["text"] for m in self.svc.snapshot()["messages"]][-5:])

    def test_orientation_fix_waits_while_the_robot_is_stopping(self):
        from apps.mill.service import ElfinError
        self.connect()
        self.arm.p[:3] = (900, 0, 900)
        self.arm.p[3:] = (0.0, 90.0, 0.0)
        self.svc.command("ucs_point", n=1)
        self.assertTrue(self.wait(lambda s: s["machine"]["points"][0] is not None))
        real, calls = self.arm.move_to_pose, []

        def stopping(*a, **kw):                                    # первые два раза контроллер ещё тормозит
            calls.append(1)
            if len(calls) <= 2:
                raise ElfinError("MoveL failed: code=20018 (RobotStopping)")
            return real(*a, **kw)
        self.arm.move_to_pose = stopping
        self.arm.p[3:] = (0.0, 89.8, 0.0)
        self.svc.command("jog", dir="y-", speed=10, frame=0)
        self.svc.command("jog_stop")
        self.assertTrue(self.wait(lambda s: abs(float(self.arm.p[4]) - 90.0) < 1e-3), self.arm.p)
        self.assertEqual(len(calls), 3)
        self.assertFalse(self.said(self.svc.snapshot(), "Ошибка робота"))

    def test_hold_jog_while_the_arm_is_still_moving(self):
        from apps.mill.service import ElfinError
        self.connect()
        real, calls = self.arm.set_speed_along_axis, []

        def moving(*a, **kw):                                      # первый тик -- рука ещё доезжает шаг / доворот
            calls.append(1)
            if len(calls) == 1:
                raise ElfinError("SpeedL failed: code=49606 (Command not allowed in Robot Moving state)")
            return real(*a, **kw)
        self.arm.set_speed_along_axis = moving
        self.svc.command("jog", dir="x+", speed=10, frame=0)
        self.svc.command("jog", dir="x+", speed=10, frame=0)
        self.assertTrue(self.wait(lambda s: len(calls) >= 2))
        self.svc.command("jog_stop")
        time.sleep(0.2)
        self.assertFalse(self.said(self.svc.snapshot(), "Ошибка робота"))

    def test_late_surface_commands_cannot_hide_stop(self):
        self.connect()
        m = self.svc.machine
        m.surface_notice = "Смещение 0.205 мм, обход отменён"
        for name in ("surface_next", "surface_hold", "surface_step"):
            self.svc.command(name, owner=7, rev=m.surface_rev - 1)
        self.svc.command("ucs_point", n=1)
        self.assertTrue(self.wait(lambda s: self.said(s, "точка 1")))
        self.assertFalse(self.said(self.svc.snapshot(), "Карта уже изменилась"))
        self.assertFalse(self.arm.moves)

    def test_limits_are_stored(self):
        self.svc.command("limits", feed=12, rapid=40, acc=800)
        self.assertTrue(self.wait(lambda s: s["machine"]["limits"]["feed"] == 12))
        self.svc.command("limits", acc=99999)
        self.assertTrue(self.wait(lambda s: self.said(s, "ускорение")))

    def test_internal_error_in_the_tick_stops_the_program(self):
        """Сбой такта не RuntimeError (ошибка в коде) -- программа снимается и рука встаёт, а не едет дальше."""
        self.connect()
        stops = []
        real_stop = self.svc.machine.stop
        def stop(reason="", **kw):
            stops.append((reason, kw.get("remember", True)))
            return real_stop(reason, **kw)
        self.svc.machine.stop = stop
        self.svc.machine.job = dict(servo=None)          # «идёт программа», такт на ней сломается
        self.svc.heartbeat()
        self.assertTrue(self.wait(lambda s: self.said(s, "Внутренняя ошибка")))
        self.assertTrue(self.wait(lambda s: self.svc.machine.job is None))
        self.assertIn(("внутренняя ошибка", False), stops)

    def test_stop_interrupts_busy_worker_and_discards_queued_motion(self):
        import threading
        self.connect()
        started, release = threading.Event(), threading.Event()
        stopped = threading.Event()
        old = self.arm.stop

        def stop():
            stopped.set()
            old()

        def busy(**kw):
            started.set()
            release.wait(3)

        self.arm.stop = stop
        self.svc.machine.start_check = busy
        self.svc.command("check")
        try:
            self.assertTrue(started.wait(1))
            self.svc.command("jog_step", dir="x+", dist=1)
            self.svc.command("stop")
            self.assertTrue(stopped.is_set())
        finally:
            release.set()
        self.assertTrue(self.wait(lambda s: self.said(s, "СТОП")))
        self.assertIsNone(self.arm.target)
        self.assertFalse(self.svc._stopping.is_set())

    def test_invalid_air_run_cannot_default_to_cutting(self):
        from fastapi.testclient import TestClient
        from apps.mill.server import create_app
        commands = []
        self.svc.command = lambda *a, **kw: commands.append((a, kw))
        with TestClient(create_app(service=self.svc, pendant=False)) as client:
            for body in ({}, {"lift": "10"}, {"lift": None}, {"lift": 10, "from_line": "bad"},
                         {"lift": 10, "period_ms": 5}, {"lift": 10, "period_ms": "20"}):
                self.assertEqual(client.post("/mill/api/cmd/run", json=body).status_code, 400)
            self.assertFalse(commands)
            self.assertEqual(client.post("/mill/api/cmd/run", json={"lift": 10}).status_code, 200)
            self.assertEqual(commands, [(("run",), {"lift": 10})])
            self.assertEqual(client.post("/mill/api/cmd/run", json={"lift": 10, "period_ms": 20}).status_code, 200)
            self.assertEqual(commands[-1], (("run",), {"lift": 10, "period_ms": 20}))

    def test_duplicate_run_does_not_confirm_a_long_move(self):
        import threading
        self.connect()
        started, release = threading.Event(), threading.Event()
        entries = []

        def run(**args):
            entries.append(args)
            started.set()
            release.wait(2)

        self.svc.machine.run = run
        try:
            self.assertTrue(self.svc.command("run", lift=10))
            self.assertTrue(started.wait(1))
            self.assertFalse(self.svc.command("run", lift=10))
        finally:
            release.set()
        self.assertTrue(self.wait(lambda _: not self.svc._pending))
        self.assertEqual(len(entries), 1)

    def test_old_tab_cannot_run_another_mode(self):
        self.connect()
        m = self.svc.machine
        m.program = "sq.nc"
        called = []
        m.run = lambda **kw: called.append(kw)
        self.svc.command("run", lift=0, expected=dict(program="sq.nc", mode="servo", digest="old"))
        self.assertTrue(self.wait(lambda s: self.said(s, "режим или проверка изменились")))
        self.assertFalse(called)

    def test_incomplete_jog_and_invalid_command_never_queued(self):
        from fastapi.testclient import TestClient
        from apps.mill.server import create_app
        commands = []
        self.svc.command = lambda *a, **kw: commands.append(a)
        with TestClient(create_app(service=self.svc, pendant=False)) as client:
            for cmd, body in (("jog", dict(dir="x+", speed=10)),
                              ("jog_step", dict(dir="x+", speed=10, frame=2, dist=1)),
                              ("surface_setup", dict(rev=1, size=3, clearance=20)),
                              ("surface_setup_start", dict(rev=1, owner=5)),
                              ("surface_scan", dict(rev=1, marks=1)),
                              ("surface_scan", dict(marks=True)),
                              ("surface_anchor", dict(rev=1, n=1, u=55, v=12.4)),
                              ("surface_anchor", dict(rev=1, pixels=[[10, 20], [20, 40]])),
                              ("surface_apply", dict(rev=1, reset_z="1")),
                              ("ucs_goto", dict(n=1)), ("run", dict(lift=0, force=1)),
                              ("run", dict(lift=10, expected={"program": "stale.nc"})),
                              ("zero_here", dict(x=0, y=0)), ("speed", dict(pct=True))):
                self.assertEqual(client.post("/mill/api/cmd/" + cmd, json=body).status_code, 400)
            self.assertFalse(commands)

    def test_shutdown_stops_arm(self):
        self.connect()
        called = []
        self.arm.stop = lambda: called.append(True)
        self.svc.shutdown()
        self.assertTrue(called)
        self.assertFalse(self.svc._thread.is_alive())

    @staticmethod
    def said(s, text):
        return any(text in m["text"] for m in s.get("messages", []))

   
if __name__ == "__main__":
    unittest.main()
