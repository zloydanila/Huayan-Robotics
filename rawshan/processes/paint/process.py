"""Painting car parts as a station process -- a placeholder: selectable on the website, does no work yet.

What the station already gives it as is: connection, camera, jog, calibration, QuickLink + tool
pick-up (the spray gun is a tool), "point the camera at", safety. What it needs that does not exist yet
(see README.md): a scan of a CURVED part -- today's grid scan, heightmap and patch merging assume a
surface close to a plane -- and spray paths over that surface.
"""
from rawshan.processes.base import Process


class PaintProcess(Process):
    name = "paint"
    title = "Покраска деталей"
    summary = "Детали машин: скан детали со всех сторон (есть) → траектория распыления (в разработке)"
    ready = False
    uses_wall_scan = False
    uses_object_scan = True
    commands = {}
