"""Tool pick-up / return in the service: teach two points, pick (lock), return (unlock), and what
happens when the lock doesn't close. Fake arm + camera (tests/fakes.py) and a fake QuickLink (~30 s)."""
import os
import tempfile
import time
import unittest

import fakes
from rawshan.hw.tool import tool_station as TS
from test_ql_service import FakeQL


class ToolService(unittest.TestCase):
    def setUp(self):
        TS.SLOTS_FILE = os.path.join(tempfile.mkdtemp(), "tool_slots.json")   # never the robot's own file
        self.svc, self.arm = fakes.make_service(calibrated=True)
        self.ql = FakeQL()
        self.svc._ql = self.ql
        x = self.arm.p[0]
        self.A = [x, -50.0, 40.0]          # approach: 30 mm above the dock
        self.D = [x, -50.0, 10.0]

    def tearDown(self):
        self.svc.shutdown()

    def msgs(self, n=6):
        return " ".join(fakes.last_messages(self.svc, n))

    def teach(self, slot=1):
        self.arm.p[:3] = self.A
        self.svc.command("tool_teach", slot=slot, which=0)
        time.sleep(0.3)
        self.arm.p[:3] = self.D
        self.svc.command("tool_teach", slot=slot, which=1)
        self.assertTrue(fakes.wait_for(lambda: "гнездо готово" in self.msgs(2), 3, self.svc), self.msgs())
        self.arm.p[:3] = [self.A[0], -20.0, 60.0]    # somewhere near

    def run_op(self, op, slot=1):
        self.svc.heartbeat()
        self.svc.command(op, slot=slot)
        self.assertTrue(fakes.wait_for(lambda: self.svc.snapshot().get("scan") is not None, 3, self.svc), self.msgs())
        # it stops above the tool and waits for «Продолжить»
        self.assertTrue(fakes.wait_for(lambda: (self.svc.snapshot().get("scan") or {}).get("waiting"), 15, self.svc),
                        self.msgs())
        self.assertLess(abs(self.arm.p[2] - self.A[2]), 1.0)            # at the approach point, not lower
        time.sleep(0.5)
        self.assertLess(abs(self.arm.p[2] - self.A[2]), 1.0)            # and stays there
        self.svc.command("tool_continue")
        self.assertTrue(fakes.wait_for(lambda: self.svc.snapshot().get("scan") is None, 30, self.svc), self.msgs())

    def test_teach_pick_and_place(self):
        self.teach()
        info = next(t for t in self.svc.snapshot()["tools"] if t["n"] == 1)
        self.assertEqual((info["approach"], info["dock"], info["dist_mm"], info["problem"]), (True, True, 30, None))
        self.run_op("tool_pick")
        self.assertTrue(self.ql.locked)
        self.assertEqual(self.ql.calls, ["lock"])
        self.assertLess(abs(self.arm.p[2] - self.A[2]), 1.0)            # backed off to the approach point
        self.assertIn("инструмент взят", self.msgs(3))
        self.run_op("tool_place")
        self.assertFalse(self.ql.locked)
        self.assertEqual(self.ql.calls, ["lock", "unlock"])
        self.assertIn("возвращён", self.msgs(3))

    def test_lock_does_not_close_backs_off_empty(self):
        self.teach()
        self.ql.fail_switch = True                                     # the coil never changes
        self.run_op("tool_pick")
        self.assertFalse(self.ql.locked)
        self.assertEqual(self.ql.calls, ["lock", "unlock"])            # opened again before leaving
        self.assertLess(abs(self.arm.p[2] - self.A[2]), 1.0)
        self.assertIn("отъехал пустым", self.msgs())

    def test_refusals(self):
        self.svc.command("tool_pick", slot=2)                         # slot 2 never taught
        time.sleep(0.4)
        self.assertIn("не обучено", self.msgs(2))
        self.teach()
        self.ql.locked = True
        self.svc.command("tool_pick", slot=1)                         # something already on the arm
        time.sleep(0.4)
        self.assertIn("уже закрыт", self.msgs(2))
        self.ql.locked = False
        self.svc.command("tool_place", slot=1)
        time.sleep(0.4)
        self.assertIn("нет инструмента", self.msgs(2))

    def test_refused_from_far_or_from_below(self):
        self.teach()
        self.arm.p[:3] = [self.A[0], -50.0 + 300.0, self.A[2]]          # 30 cm aside: straight across the table
        time.sleep(0.4)
        info = next(t for t in self.svc.snapshot()["tools"] if t["n"] == 1)
        self.assertIn("от точки подхода", info["start"])                # the panel shows it before any press
        self.svc.command("tool_pick", slot=1)
        time.sleep(0.4)
        self.assertIn("от точки подхода", self.msgs(2))
        self.assertIsNone(self.svc.snapshot().get("scan"))
        self.arm.p[:3] = [self.A[0], -50.0 + 60.0, self.A[2] - 50.0]    # near, but 5 cm lower
        self.svc.command("tool_pick", slot=1)
        time.sleep(0.4)
        self.assertIn("ниже точки подхода", self.msgs(2))
        self.assertIsNone(self.svc.snapshot().get("scan"))
        self.assertEqual(self.ql.calls, [])

    def test_stop_button_stops_it(self):
        self.teach()
        self.svc.heartbeat()
        self.svc.command("tool_pick", slot=1)
        self.assertTrue(fakes.wait_for(lambda: self.svc.snapshot().get("scan") is not None, 3, self.svc))
        self.svc.command("stop")
        self.assertTrue(fakes.wait_for(lambda: self.svc.snapshot().get("scan") is None, 3, self.svc))
        self.assertEqual(self.ql.calls, [])



class ToolServiceSilentLock(ToolService):
    """The QuickLink stops answering at the dock (Modbus 40059 on 02.12): retry, then stop in place."""
    def test_lock_silent_stops_at_dock(self):
        self.teach()
        orig = self.ql.is_locked
        ok_reads = [1]                                 # the pre-start check answers, then silence

        def flaky():
            if ok_reads[0]:
                ok_reads[0] -= 1
                return orig()
            raise fakes_err("Modbus read_coil failed: code=40059")
        self.ql.is_locked = flaky
        self.ql.lock = lambda: (_ for _ in ()).throw(fakes_err("Modbus read_coil failed: code=40059"))
        self.svc.heartbeat()
        self.svc.command("tool_pick", slot=1)
        self.assertTrue(fakes.wait_for(lambda: (self.svc.snapshot().get("scan") or {}).get("waiting"), 15, self.svc),
                        self.msgs())
        self.svc.command("tool_continue")
        self.assertTrue(fakes.wait_for(lambda: self.svc.snapshot().get("scan") is None, 30, self.svc), self.msgs())
        self.assertLess(abs(self.arm.p[2] - self.D[2]), 1.0)            # stayed at the dock, did not drive away
        self.assertIn("не отвечает", self.msgs())

    # the inherited tests are not repeated here
    test_teach_pick_and_place = test_lock_does_not_close_backs_off_empty = None
    test_refusals = test_stop_button_stops_it = test_refused_from_far_or_from_below = None


def fakes_err(text):
    from rawshan.hw.arm.elfin_arm import ElfinError
    return ElfinError(text)


if __name__ == "__main__":
    unittest.main()
