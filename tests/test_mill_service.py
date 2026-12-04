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
        self.assertTrue(self.wait(lambda s: self.said(s, "сначала задайте UCS")))
        self.svc.command("jog", dir="q+", speed=5)                  # неизвестное направление
        self.assertTrue(self.wait(lambda s: self.said(s, "направление джога")))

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
        self.svc.machine.stop = lambda reason="": (stops.append(reason), real_stop(reason))
        self.svc.machine.job = dict(servo=None)          # «идёт программа», такт на ней сломается
        self.svc.heartbeat()
        self.assertTrue(self.wait(lambda s: self.said(s, "Внутренняя ошибка")))
        self.assertTrue(self.wait(lambda s: self.svc.machine.job is None))
        self.assertIn("внутренняя ошибка", stops)

    @staticmethod
    def said(s, text):
        return any(text in m["text"] for m in s.get("messages", []))

   
if __name__ == "__main__":
    unittest.main()