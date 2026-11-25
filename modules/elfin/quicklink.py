"""QuickLink tool-changer control, reached through Elfin's RS485 Modbus
bridge (modbus_bridge.py) -- not a direct serial/pyserial connection, unlike
vendor/quicklink-sdk/handsfree_quick_link/demo/python/quick_link_driver.py,
which talks to QuickLink over its own USB/COM port. Register map and
semantics below are taken from that reference driver (same vendor device,
same Modbus register layout) -- only the transport differs here.

Register map (vendor/quicklink-sdk/handsfree_quick_link/README.md section 6):
    coil 0x0000           -- lock state/command
    coil 0x0001           -- power state/command
    holding register 0x0000 -- temperature, degC, signed int16
    holding register 0x0001 -- firmware version, 0xMMmm (major.minor)

Per the vendor README: "lock" auto-powers on; "unlock" auto-powers off --
that's QuickLink's own firmware behaviour, not something this wrapper
does.

Confirmed on real hardware (2026-11-10): lock()/unlock() writes
(coil 0x0000) routinely raise ElfinError (code 40062 on lock, 40063 on
unlock -- Modbus response timeout) even though the physical lock/unlock
DOES happen -- audibly/visibly confirmed while the write call was still
raising. power_on()/power_off() (coil 0x0001) did not show this after
enabling Elfin's "Send pre-processing command before function commands"
Modbus slave setting, but lock/unlock kept failing regardless -- most
likely explanation: lock/unlock is a compound operation on the device side
(mechanical latch engage/disengage AND a cascaded power toggle per the
README line above), taking longer to complete+acknowledge than a bare
power toggle, and Elfin's internal Modbus response timeout is too short
for that slower compound case specifically (not a protocol/support
problem -- reads and the simpler power writes are unaffected). This makes
the reported ElfinError a false negative: the write's return code lies
about whether the command took effect.

_write_coil_confirmed() below works around this by re-reading the coil
after a failed write and treating a changed state as success -- only
re-raises if the coil truly didn't change. Costs one extra read on the
(currently common) false-negative path; negligible next to the write's own
multi-hundred-ms round trip.
"""
from dataclasses import dataclass

from elfin_arm import ElfinError
from modbus_bridge import ModbusBridge

COIL_LOCK = 0x0000
COIL_POWER = 0x0001
HR_TEMPERATURE = 0x0000
HR_FIRMWARE_VERSION = 0x0001


@dataclass
class QuickLinkStatus:
    locked: bool
    powered: bool
    temperature_c: int


class QuickLink:
    """One QuickLink tool-changer on an Elfin RS485 Modbus bus.

    slave_id defaults to 1 (QuickLink's own factory default, per the vendor
    README) -- pass the configured value if it was changed.
    """

    def __init__(self, bridge: ModbusBridge, slave_id: int = 1):
        self.bridge = bridge
        self.slave_id = slave_id

    def _write_coil_confirmed(self, addr: int, value: bool, what: str):
        """write_coil(), but a reported failure is re-checked with a
        read_coil() before being trusted -- see this module's docstring for
        why lock/unlock specifically produce false-negative ElfinErrors on
        real hardware. Re-raises the original error if the coil's actual
        state still doesn't match `value` after the write -- that case is a
        real failure, not just a slow acknowledgement."""
        try:
            self.bridge.write_coil(self.slave_id, addr, value)
        except ElfinError as e:
            actual = self.bridge.read_coil(self.slave_id, addr)
            if actual != value:
                raise ElfinError(
                    f"{what} failed and coil state did not change (still {actual}): {e}"
                ) from e
            # Command took effect despite the reported error -- swallow it.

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
        """0xMMmm packed as (major << 8) | minor, e.g. 0x0100 -> "1.0"."""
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
