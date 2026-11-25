"""QuickLink logic without hardware: a fake Modbus bridge instead of the controller.

Checks quicklink.py only -- lock/unlock/power, the false-negative workaround in
_write_coil_confirmed (controller reports an error although the coil did change),
temperature sign handling, firmware version, read_status, slave id.
"""
import os
import sys
import unittest

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "modules", "elfin"))

from elfin_arm import ElfinError  # noqa: E402
from quicklink import (QuickLink, QuickLinkStatus, COIL_LOCK, COIL_POWER,  # noqa: E402
                       HR_TEMPERATURE, HR_FIRMWARE_VERSION)


class FakeBridge:
    """Stands in for ModbusBridge: coils and registers in dicts, plus switches to
    imitate the controller's behaviour on writes."""

    def __init__(self):
        self.coils = {COIL_LOCK: False, COIL_POWER: False}
        self.registers = {HR_TEMPERATURE: 25, HR_FIRMWARE_VERSION: 0x0100}
        self.write_raises = False    # write_coil raises ElfinError...
        self.write_applies = True    # ...and the value is (True) or is not (False) written anyway
        self.read_raises = False     # every read raises ElfinError
        self.calls = []              # (method, slave_id, addr, value) -- to check what was sent
        self.apply_after_reads = 0   # the written value shows up only after this many read_coil() calls
        self._pending = None

    def write_coil(self, slave_id, addr, value):
        self.calls.append(("write_coil", slave_id, addr, value))
        if self.write_applies:
            if self.apply_after_reads:
                self._pending = [addr, value, self.apply_after_reads]
            else:
                self.coils[addr] = value
        if self.write_raises:
            raise ElfinError(f"Modbus write_coil(slave={slave_id}, addr=0x{addr:04X}) failed: code=40062")

    def read_coil(self, slave_id, addr):
        self.calls.append(("read_coil", slave_id, addr, None))
        if self._pending:
            self._pending[2] -= 1
            if self._pending[2] <= 0:
                self.coils[self._pending[0]] = self._pending[1]
                self._pending = None
        if self.read_raises:
            raise ElfinError("Modbus read_coil failed: code=40061")
        return self.coils[addr]

    def read_holding_registers(self, slave_id, addr, count=1):
        self.calls.append(("read_holding_registers", slave_id, addr, count))
        if self.read_raises:
            raise ElfinError("Modbus read_holding_registers failed: code=40061")
        return [self.registers[addr + i] for i in range(count)]


class LockAndPower(unittest.TestCase):
    def setUp(self):
        self.bridge = FakeBridge()
        self.ql = QuickLink(self.bridge)

    def test_lock(self):
        self.ql.lock()
        self.assertTrue(self.ql.is_locked())

    def test_unlock(self):
        self.bridge.coils[COIL_LOCK] = True
        self.ql.unlock()
        self.assertFalse(self.ql.is_locked())

    def test_power_on_and_off(self):
        self.ql.power_on()
        self.assertTrue(self.ql.is_powered())
        self.ql.power_off()
        self.assertFalse(self.ql.is_powered())

    def test_lock_does_not_touch_power_coil(self):
        self.ql.lock()
        self.assertFalse(self.bridge.coils[COIL_POWER])

    def test_successful_write_does_not_reread(self):
        self.ql.lock()
        self.assertEqual([c[0] for c in self.bridge.calls], ["write_coil"])


class FalseNegativeWorkaround(unittest.TestCase):
    """Controller says "error" (timeout 40062/40063) -- trust it only if the coil really did not change."""

    def setUp(self):
        self.bridge = FakeBridge()
        self.ql = QuickLink(self.bridge, confirm_timeout_s=0)
        self.bridge.write_raises = True

    def test_lock_false_error_is_swallowed(self):
        self.bridge.write_applies = True
        self.ql.lock()                       # must not raise
        self.assertTrue(self.ql.is_locked())

    def test_unlock_false_error_is_swallowed(self):
        self.bridge.coils[COIL_LOCK] = True
        self.bridge.write_applies = True
        self.ql.unlock()
        self.assertFalse(self.ql.is_locked())

    def test_false_error_rereads_the_same_coil(self):
        self.bridge.write_applies = True
        self.ql.lock()
        self.assertEqual([c[0] for c in self.bridge.calls], ["write_coil", "read_coil"])
        self.assertEqual(self.bridge.calls[1][2], COIL_LOCK)

    def test_slow_lock_is_confirmed_by_polling(self):
        # robot 2026-11-25: 40062 after ~0.2 s, the coil reads 1 only ~0.8 s later
        self.bridge.write_applies = True
        self.bridge.apply_after_reads = 3
        ql = QuickLink(self.bridge, confirm_timeout_s=2.0, poll_s=0.001)
        ql.lock()                                   # must not raise
        self.assertTrue(ql.is_locked())
        self.assertEqual([c[0] for c in self.bridge.calls].count("read_coil"), 4)  # 3 polls + is_locked

    def test_real_lock_failure_raises(self):
        self.bridge.write_applies = False
        with self.assertRaises(ElfinError) as ctx:
            self.ql.lock()
        self.assertIn("lock", str(ctx.exception))
        self.assertFalse(self.ql.is_locked())

    def test_real_power_failure_raises(self):
        self.bridge.write_applies = False
        with self.assertRaises(ElfinError):
            self.ql.power_on()

    def test_real_failure_keeps_original_error(self):
        self.bridge.write_applies = False
        with self.assertRaises(ElfinError) as ctx:
            self.ql.unlock() if self.bridge.coils[COIL_LOCK] else self.ql.lock()
        self.assertIsInstance(ctx.exception.__cause__, ElfinError)
        self.assertIn("40062", str(ctx.exception))

    def test_error_when_already_in_target_state_counts_as_success(self):
        # Known limitation: the coil was already locked, the write failed for real,
        # but the re-read shows "locked" -- indistinguishable from a false error.
        self.bridge.coils[COIL_LOCK] = True
        self.bridge.write_applies = False
        self.ql.lock()                       # does not raise
        self.assertTrue(self.ql.is_locked())

    def test_reread_failure_propagates(self):
        self.bridge.write_applies = False
        self.bridge.read_raises = True
        with self.assertRaises(ElfinError):
            self.ql.lock()


class Readings(unittest.TestCase):
    def setUp(self):
        self.bridge = FakeBridge()
        self.ql = QuickLink(self.bridge)

    def temp(self, raw):
        self.bridge.registers[HR_TEMPERATURE] = raw
        return self.ql.get_temperature_c()

    def test_temperature_positive(self):
        self.assertEqual(self.temp(25), 25)

    def test_temperature_zero(self):
        self.assertEqual(self.temp(0), 0)

    def test_temperature_negative(self):
        self.assertEqual(self.temp(0xFFFB), -5)    # 65531 on the wire

    def test_temperature_int16_limits(self):
        self.assertEqual(self.temp(0x7FFF), 32767)
        self.assertEqual(self.temp(0x8000), -32768)
        self.assertEqual(self.temp(0xFFFF), -1)

    def test_firmware_version(self):
        self.bridge.registers[HR_FIRMWARE_VERSION] = 0x0100
        self.assertEqual(self.ql.get_firmware_version(), "1.0")
        self.bridge.registers[HR_FIRMWARE_VERSION] = 0x0203
        self.assertEqual(self.ql.get_firmware_version(), "2.3")
        self.bridge.registers[HR_FIRMWARE_VERSION] = 0x0A0C
        self.assertEqual(self.ql.get_firmware_version(), "10.12")

    def test_read_status(self):
        self.bridge.coils[COIL_LOCK] = True
        self.bridge.coils[COIL_POWER] = False
        self.bridge.registers[HR_TEMPERATURE] = 0xFFFE
        self.assertEqual(self.ql.read_status(), QuickLinkStatus(locked=True, powered=False, temperature_c=-2))

    def test_read_error_propagates(self):
        self.bridge.read_raises = True
        with self.assertRaises(ElfinError):
            self.ql.get_temperature_c()
        with self.assertRaises(ElfinError):
            self.ql.is_locked()


class SlaveId(unittest.TestCase):
    def test_default_slave_id_is_1(self):
        bridge = FakeBridge()
        ql = QuickLink(bridge)
        ql.lock()
        ql.get_temperature_c()
        self.assertTrue(all(c[1] == 1 for c in bridge.calls))

    def test_custom_slave_id_is_used_everywhere(self):
        bridge = FakeBridge()
        bridge.write_raises = True           # also covers the re-read path
        ql = QuickLink(bridge, slave_id=3, confirm_timeout_s=0)
        ql.lock()
        ql.read_status()
        self.assertTrue(bridge.calls)
        self.assertTrue(all(c[1] == 3 for c in bridge.calls))


if __name__ == "__main__":
    unittest.main()
