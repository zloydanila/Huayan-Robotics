"""Сервис фрезеровщика (apps/mill/service.py) на поддельной руке: подключение, команда, снимок."""
import time
import unittest

import fakes
from apps.mill import service as MS


class MillServiceTest(unittest.TestCase):
    def setUp(self):
        self.arm = fakes.FakeArm()
        self._old = MS.ElfinArm
        MS.ElfinArm = lambda host, port: self.arm        # вместо настоящей руки
        self.svc = MS.MillService()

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

    @staticmethod
    def said(s, text):
        return any(text in m["text"] for m in s.get("messages", []))

   
if __name__ == "__main__":
    unittest.main()