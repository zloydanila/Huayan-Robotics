"""QuickLink in the robot service (panel buttons "Взять" / "Отпустить"): status in the
snapshot, lock/unlock commands, refusal while the arm moves, errors never fault the arm.
Fake arm + camera (tests/fakes.py) and a fake QuickLink (~5 s)."""
import time
import unittest

import fakes
from fakes import S
from rawshan.hw.arm.elfin_arm import ElfinError
from rawshan.hw.tool.quicklink import QuickLinkStatus


class FakeQL:
    def __init__(self):
        self.locked = self.powered = False
        self.fail_switch = False   # lock/unlock raise (the coil never changed)
        self.fail_read = False     # read_status raises (no QuickLink on the bus)
        self.calls = []

    def lock(self):
        self.calls.append("lock")
        if self.fail_switch:
            raise ElfinError("lock failed and coil state did not change (still False): code=40062")
        self.locked = self.powered = True

    def unlock(self):
        self.calls.append("unlock")
        if self.fail_switch:
            raise ElfinError("unlock failed and coil state did not change (still True): code=40062")
        self.locked = self.powered = False

    def is_locked(self):
        if self.fail_read:
            raise ElfinError("Modbus read_coil failed: code=40063")
        return self.locked

    def read_status(self):
        if self.fail_read:
            raise ElfinError("Modbus read_coil failed: code=40063")
        return QuickLinkStatus(locked=self.locked, powered=self.powered, temperature_c=36)


class QuickLinkService(unittest.TestCase):
    def setUp(self):
        self.svc, self.arm = fakes.make_service(calibrated=True)
        self.ql = FakeQL()
        self.svc._ql = self.ql

    def tearDown(self):
        self.svc.shutdown()

    def ql_snap(self):
        return self.svc.snapshot().get("quicklink")

    def test_status_shows_up_in_snapshot(self):
        self.assertTrue(fakes.wait_for(lambda: self.ql_snap() is not None, 3, self.svc))
        self.assertEqual(self.ql_snap(), dict(locked=False, powered=False, temp_c=36))

    def test_lock_then_unlock(self):
        self.svc.command("ql_lock")
        self.assertTrue(fakes.wait_for(lambda: (self.ql_snap() or {}).get("locked") is True, 3, self.svc))
        self.assertTrue(self.ql_snap()["powered"])
        self.svc.command("ql_unlock")
        self.assertTrue(fakes.wait_for(lambda: (self.ql_snap() or {}).get("locked") is False, 3, self.svc))
        self.assertEqual(self.ql.calls, ["lock", "unlock"])
        self.assertTrue(any("готово" in m for m in fakes.last_messages(self.svc, 4)))

    def test_refused_while_arm_moves(self):
        self.svc._arm_moving = lambda: True
        self.svc.command("ql_unlock")
        time.sleep(0.5)
        self.assertEqual(self.ql.calls, [])
        self.assertTrue(any("движении" in m for m in fakes.last_messages(self.svc)))

    def test_failed_lock_is_a_message_not_a_fault(self):
        self.ql.fail_switch = True
        self.svc.command("ql_lock")
        self.assertTrue(fakes.wait_for(lambda: any("не получилось" in m for m in fakes.last_messages(self.svc)),
                                       3, self.svc))
        self.assertEqual(self.svc.snapshot()["status"], "ready")
        self.assertNotEqual(self.svc.controller.state, S.STATE_FAULT)
        self.assertFalse(self.ql_snap()["locked"])

    def test_read_error_is_shown_not_a_fault(self):
        self.ql.fail_read = True
        self.assertTrue(fakes.wait_for(lambda: "error" in (self.ql_snap() or {}), 3, self.svc))
        self.assertIn("40063", self.ql_snap()["error"])
        self.assertEqual(self.svc.snapshot()["status"], "ready")

    def test_not_polled_while_arm_moves(self):
        self.svc._arm_moving = lambda: True
        self.svc._ql_state, self.svc._ql_next = None, 0.0
        time.sleep(1.5)
        self.assertIsNone(self.ql_snap())


if __name__ == "__main__":
    unittest.main()
