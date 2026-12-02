"""Milling as a station process: the arm as a 3-axis mill running G-code (README.md -- the plan by steps).

So far no arm commands: the panel's «Фрезеровка» section loads a G-code program and shows it in 3D through
the web routes (apps/web/routes/milling.py -> programs.py / gcode.py), which need no robot. Next: the UCS
of the part (ucs.py), the kinematics check of the whole path, the run itself.

What the station already gives it as is: connection, camera, jog, distance / axis calibration,
QuickLink + tool pick-up from a taught slot (the spindle is a tool), "point the camera at", safety.
"""
from rawshan.processes.base import Process


class MillingProcess(Process):
    name = "milling"
    title = "Фрезеровка"
    summary = "3 оси по G-code: загрузка и просмотр программы (есть) → UCS, проверка, запуск (в разработке)"
    ready = False
    uses_wall_scan = False
    commands = {}
