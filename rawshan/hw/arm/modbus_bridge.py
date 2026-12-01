"""Thin wrapper around CPSClient's HRIF_ReadEndHoldingRegisters/
HRIF_WriteEndHoldingRegisters -- Elfin's RS485 Modbus RTU master/bridge to
end-effector tooling (QuickLink, and any future RS485 Modbus device on the
same bus).

Despite the "HoldingRegisters" name on both wire commands, the nFunction
parameter is documented in CPS.py's HRIF_ReadEndHoldingRegisters docstring
(vendor/elfin-sdk/CPS.py, around line 6780) as accepting any of the 8
standard Modbus function codes -- 0x01 read coil, 0x02 read discrete input,
0x03 read holding register, 0x04 read input register, 0x05 write single
coil, 0x06 write single holding register, 0x0f write multiple coils, 0x10
write multiple holding registers -- not just holding-register codes. This
module exposes that full range (coils + holding registers), not just the
registers the method name implies.

Confirmed on real hardware (2026-11-25, QuickLink): the controller does relay
coil function codes -- 0x01 read coil and 0x05 write single coil work, as do
0x02 / 0x03. Coil writes must use 0xFF00 / 0x0000 (write_coil() does); a slave
that answers too slowly makes the controller report 40062 even though the
write took effect -- see quicklink.py for how that is handled. An address the
slave doesn't have comes back as 40063.

Only one device (QuickLink) is known to be on this bus today -- no request
queue/locking here. HRIF_*'s underlying sendAndRecv is a blocking
request/response over TCP to the control box, so concurrent calls from a
single process are naturally serialized already; add a threading.Lock here
if a second caller thread (not just a second device) shows up, not before.
"""
from rawshan.hw.arm.elfin_arm import ElfinArm, ElfinError

FUNC_READ_COILS = 0x01
FUNC_READ_DISCRETE_INPUTS = 0x02
FUNC_READ_HOLDING_REGISTERS = 0x03
FUNC_READ_INPUT_REGISTERS = 0x04
FUNC_WRITE_SINGLE_COIL = 0x05
FUNC_WRITE_SINGLE_HOLDING_REGISTER = 0x06
FUNC_WRITE_MULTIPLE_COILS = 0x0F
FUNC_WRITE_MULTIPLE_HOLDING_REGISTERS = 0x10

COIL_ON = 0xFF00
COIL_OFF = 0x0000


class ModbusBridge:
    """One Elfin control box's RS485 Modbus master, reached through its
    CPSClient connection. Takes an already-connected ElfinArm rather than
    opening its own connection -- there is exactly one control box, and
    elfin_arm.py already owns bring-up/teardown for it."""

    def __init__(self, arm: ElfinArm):
        self.arm = arm

    def _check(self, nret, what: str):
        if isinstance(nret, (list, tuple)):
            nret = nret[0] if nret else -1
        if int(nret) != 0:
            raise ElfinError(f"Modbus {what} failed: code={nret}")

    def read_coil(self, slave_id: int, addr: int) -> bool:
        """Read one coil (function 0x01). Returns True/False."""
        result = []
        nret = self.arm.cps.HRIF_ReadEndHoldingRegisters(
            self.arm.box_id, self.arm.rbt_id, slave_id, FUNC_READ_COILS, addr, 1, result
        )
        self._check(nret, f"read_coil(slave={slave_id}, addr=0x{addr:04X})")
        return bool(int(result[0]))

    def write_coil(self, slave_id: int, addr: int, value: bool):
        """Write one coil (function 0x05). value=True -> 0xFF00, False -> 0x0000
        per standard Modbus write-single-coil wire format."""
        nret = self.arm.cps.HRIF_WriteEndHoldingRegisters(
            self.arm.box_id, self.arm.rbt_id, slave_id, FUNC_WRITE_SINGLE_COIL, addr, 1,
            [COIL_ON if value else COIL_OFF],
        )
        self._check(nret, f"write_coil(slave={slave_id}, addr=0x{addr:04X}, value={value})")

    def read_holding_registers(self, slave_id: int, addr: int, count: int = 1) -> list:
        """Read `count` holding registers (function 0x03), max 12 per
        CPS.py's docstring. Returns a list of raw unsigned 16-bit ints --
        callers needing signed/float interpretation convert themselves
        (see quicklink.py's temperature handling for the signed-int16 case)."""
        result = []
        nret = self.arm.cps.HRIF_ReadEndHoldingRegisters(
            self.arm.box_id, self.arm.rbt_id, slave_id, FUNC_READ_HOLDING_REGISTERS, addr, count, result
        )
        self._check(nret, f"read_holding_registers(slave={slave_id}, addr=0x{addr:04X}, count={count})")
        return [int(v) for v in result[:count]]

    def write_holding_register(self, slave_id: int, addr: int, value: int):
        """Write one holding register (function 0x06)."""
        nret = self.arm.cps.HRIF_WriteEndHoldingRegisters(
            self.arm.box_id, self.arm.rbt_id, slave_id, FUNC_WRITE_SINGLE_HOLDING_REGISTER, addr, 1, [value]
        )
        self._check(nret, f"write_holding_register(slave={slave_id}, addr=0x{addr:04X}, value={value})")
