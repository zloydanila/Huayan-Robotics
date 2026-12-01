"""The processes the station offers on the website, in the order of the panel's switch.

A new process: a package rawshan/processes/<name>/ with a Process subclass (rawshan/processes/base.py),
added here. Nothing else in the station changes; the web server takes the allowed commands from here.
"""
from rawshan.processes.milling.process import MillingProcess
from rawshan.processes.paint.process import PaintProcess
from rawshan.processes.plaster.process import PlasterProcess

PROCESSES = (PlasterProcess, MillingProcess, PaintProcess)
DEFAULT = PlasterProcess.name


def names():
    return [p.name for p in PROCESSES]


def commands() -> dict:
    """Every process command the panel may send: name -> allowed JSON arguments. Names are unique across
    processes (a command always belongs to exactly one)."""
    out = {}
    for p in PROCESSES:
        for name, args in p.commands.items():
            assert name not in out, f"command {name} in two processes"
            out[name] = set(args)
    return out


def owner(command: str):
    """The process class a command belongs to, or None."""
    return next((p for p in PROCESSES if command in p.commands), None)
