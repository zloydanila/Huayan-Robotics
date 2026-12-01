"""Milling as a station process -- a placeholder: selectable on the website, does no work yet.

What the station already gives it as is: connection, camera, jog, distance / axis calibration,
QuickLink + tool pick-up from a taught slot (the spindle is a tool), "point the camera at", safety.
Still to decide before any code here (see README.md): what is milled, the tool and its TCP, how the
surface is scanned, the toolpath.
"""
from rawshan.processes.base import Process


class MillingProcess(Process):
    name = "milling"
    title = "Фрезеровка"
    summary = "В разработке: процесс ещё не определён"
    ready = False
    uses_wall_scan = False
    commands = {}
