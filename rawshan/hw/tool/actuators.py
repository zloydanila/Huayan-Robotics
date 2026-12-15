"""What a tool switches on and off through the control box's outputs (docs/tool_io.md, variant A): the spray
gun's / the hopper's air valve now; the spindle and the pump later.

Which box output is which -- calib/tool_io.json (this robot's wiring, not in git):
    {"spray_valve_do": 1}
No file: the proposed wiring of docs/tool_io.md (DO1 = the air valve). Valves are normally closed: no 24 V
-- no air, and the robot's E-stop must cut them in hardware; this code is not the safety.

The station keeps one ToolIO and calls all_off() whenever an arm job ends in any way (STOP, fault, heartbeat
lost, disconnect, the job done); a process switches outputs only from inside its arm job.
"""
import json
import os

from rawshan.core.paths import calib_file

DEFAULTS = dict(spray_valve_do=1)


def config_file():
    return calib_file("tool_io.json")


def load_config(path: str = None) -> dict:
    cfg = dict(DEFAULTS)
    p = path or config_file()
    if os.path.isfile(p):
        with open(p, encoding="utf-8") as f:
            cfg.update(json.load(f))
    return cfg


class Valve:
    """One normally-closed valve on a box DO. `maybe_open`: an open was asked (now or armed ahead in the
    controller) and no close since -- what all_off() has to undo."""

    def __init__(self, bit: int):
        self.bit = int(bit)
        self.maybe_open = False

    def open(self, arm):
        self.maybe_open = True
        arm.set_box_do(self.bit, True)

    def close(self, arm):
        arm.set_box_do(self.bit, False)
        self.maybe_open = False

    def open_before(self, arm, dist_mm: float):
        """Armed in the controller: opens dist_mm before the end of a move (box_do_before_target)."""
        self.maybe_open = True
        arm.box_do_before_target(self.bit, True, dist_mm)

    def close_before(self, arm, dist_mm: float):
        arm.box_do_before_target(self.bit, False, dist_mm)


class ToolIO:
    def __init__(self, cfg: dict = None):
        self.cfg = load_config() if cfg is None else dict(DEFAULTS, **cfg)
        self.spray = Valve(self.cfg["spray_valve_do"])

    def valves(self):
        return [self.spray]

    @property
    def maybe_on(self) -> bool:
        return any(v.maybe_open for v in self.valves())

    def all_off(self, arm):
        """Every output off now. Raises what the arm raises -- the caller decides (the station logs it)."""
        for v in self.valves():
            v.close(arm)
