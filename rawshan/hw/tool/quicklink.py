"""QuickLink tool-changer control, reached through Elfin's RS485 Modbus
bridge (modbus_bridge.py) -- not a direct serial/pyserial connection. The
register map and semantics follow the vendor's QuickLink SDK
(handsfree_quick_link: README + demo/python/quick_link_driver.py, which talks
to QuickLink over its own USB/COM port) -- that SDK is NOT in this repo's
vendor/ (open item, PROJECT_LOG 2026-11-25); everything below that matters
was confirmed on the robot. Report and memory map: docs/quicklink.md in the repo root.

Register map (vendor README section 6), confirmed on the robot 2026-11-25,
firmware 1.1, slave id 1 (experiments/elfin/quicklink_probe.py + a dump of
addresses 0..7 before / after lock):
    coil 0x0000             -- lock state/command   (discrete input 0 mirrors it, read-only)
    coil 0x0001             -- power state/command  (discrete input 1 mirrors it, read-only)
    holding register 0x0000 -- temperature, degC, signed int16 (36..37 at rest)
    holding register 0x0001 -- firmware version, 0xMMmm (0x0101 = "1.1")
    holding registers 2, 3  -- 1 and 5 (probably slave id and line speed code; unused here)
    holding register 0x0005 -- 0 -> 1 on a successful lock (tool present/locked?; unused here)
    input registers, coils/discretes >= 2 -- not present: the controller answers 40063
Per the vendor README: "lock" auto-powers on; "unlock" auto-powers off --
QuickLink's own firmware behaviour (seen: power 0 -> 1 together with the lock).

Writes and the controller's Modbus timeout (measured 2026-11-25):
  * coil writes must be 0xFF00 / 0x0000 (standard Modbus); a write of 1 is
    not understood by the device -> no action, controller code 40059 (timeout).
  * lock (0xFF00) does act, but the controller gives up waiting for the reply
    after ~0.2 s and reports 40062 ("Modbus response timeout"); the coil reads
    1 (locked, powered) ~0.8 s after the command. unlock usually returns OK.
  * without the tool plate on the changer the latch still clicks, but the
    coil stays 0 -- it reports the actual locking, not the command.
So a reported error on a write is a false negative as long as the coil does
reach the requested state shortly after: _write_coil_confirmed() polls the
coil for up to CONFIRM_TIMEOUT_S and only raises if it never gets there.

Known limitation: if the coil was ALREADY in the requested state, a write that
really failed is indistinguishable from a false error and counts as success
(tests/test_quicklink.py pins this down).
"""
import time
from dataclasses import dataclass

from rawshan.hw.arm.elfin_arm import ElfinError
from rawshan.hw.arm.modbus_bridge import ModbusBridge

COIL_LOCK = 0x0000
COIL_POWER = 0x0001
HR_TEMPERATURE = 0x0000
HR_FIRMWARE_VERSION = 0x0001

CONFIRM_TIMEOUT_S = 2.0   # lock+power is confirmed ~0.8 s after the command (2026-11-25); 2 s leaves margin
CONFIRM_POLL_S = 0.1      # re-read period while waiting


@dataclass
class QuickLinkStatus:
    locked: bool
    powered: bool
    temperature_c: int


class QuickLink:
    """One QuickLink tool-changer on an Elfin RS485 Modbus bus.

    slave_id defaults to 1 (QuickLink's own factory default, per the vendor
    README; confirmed on the robot) -- pass the configured value if it was changed.
    confirm_timeout_s / poll_s: how long and how often a write that reported an
    error is re-checked (tests pass 0 so a real failure is reported at once).
    """

    def __init__(self, bridge: ModbusBridge, slave_id: int = 1,
                 confirm_timeout_s: float = CONFIRM_TIMEOUT_S, poll_s: float = CONFIRM_POLL_S):
        self.bridge = bridge
        self.slave_id = slave_id
        self.confirm_timeout_s = confirm_timeout_s
        self.poll_s = poll_s

    def _write_coil_confirmed(self, addr: int, value: bool, what: str):
        """write_coil(), but a reported failure is re-checked by polling
        read_coil() for up to confirm_timeout_s before being trusted -- see this
        module's docstring for why lock/unlock produce false-negative
        ElfinErrors on real hardware (the controller stops waiting before the
        device has finished). Re-raises the original error, chained, if the
        coil never reaches `value` -- that case is a real failure."""
        try:
            self.bridge.write_coil(self.slave_id, addr, value)
            return
        except ElfinError as e:
            err = e
        deadline = time.monotonic() + self.confirm_timeout_s
        while True:
            actual = self.bridge.read_coil(self.slave_id, addr)
            if actual == value:
                return    # command took effect despite the reported error
            if time.monotonic() >= deadline:
                raise ElfinError(
                    f"{what} failed and coil state did not change (still {actual}): {err}"
                ) from err
            time.sleep(self.poll_s)

    def lock(self):
        self._write_coil_confirmed(COIL_LOCK, True, "lock")

    def unlock(self):
        self._write_coil_confirmed(COIL_LOCK, False, "unlock")

    def power_on(self):
        self._write_coil_confirmed(COIL_POWER, True, "power_on")

    def power_off(self):
        self._write_coil_confirmed(COIL_POWER, False, "power_off")

    def is_locked(self) -> bool:
        return self.bridge.read_coil(self.slave_id, COIL_LOCK)

    def is_powered(self) -> bool:
        return self.bridge.read_coil(self.slave_id, COIL_POWER)

    def get_temperature_c(self) -> int:
        """Signed int16 -- can be negative (per vendor README section 7.4)."""
        raw = self.bridge.read_holding_registers(self.slave_id, HR_TEMPERATURE, 1)[0]
        return raw - 0x10000 if raw > 0x7FFF else raw

    def get_firmware_version(self) -> str:
        """0xMMmm packed as (major << 8) | minor, e.g. 0x0101 -> "1.1"."""
        raw = self.bridge.read_holding_registers(self.slave_id, HR_FIRMWARE_VERSION, 1)[0]
        return f"{(raw >> 8) & 0xFF}.{raw & 0xFF}"

    def read_status(self) -> QuickLinkStatus:
        """Convenience bundle of the three values the vendor ROS driver
        reports together on /quick_link/status -- one call per field here
        (no batched multi-register read for mixed coil+HR types)."""
        return QuickLinkStatus(
            locked=self.is_locked(),
            powered=self.is_powered(),
            temperature_c=self.get_temperature_c(),
        )
