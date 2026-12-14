"""Generate time-aligned E10-L poses for wall playback, without station access."""
from functools import lru_cache
import math

import numpy as np

from experiments.sim.plaster_preview import CELL, WIDTH, HEIGHT
from rawshan.hw.arm import elfin_kinematics as kin
from rawshan.station.sim.arm import SimArm

BASE_Z = 160.  # virtual riser in the simulation's wall coordinates
WALL_Z = 400-HEIGHT/2-BASE_Z
SCAN_X, LAY_X = 675., 700.
CAM_Y, CAM_Z = -16., -71.  # centre lens offset for the viewer's virtual tool


def flange(u, v, camera):
    return (SCAN_X if camera else LAY_X,
            u*CELL-WIDTH/2-(CAM_Y if camera else 0),
            v*CELL+WALL_Z-(CAM_Z if camera else 0))


@lru_cache(maxsize=24000)
def pose(x, y, z):
    # Fixed orientation: tool Z points to world X, local X along wall Y.
    q = kin.ik([x, y, z, 90, 0, 90], [0, 0, 120, 0, -40, 90])
    if q is None:
        raise ValueError("Точка вне рабочей зоны симулятора")
    f = kin.joint_frames(q)
    if np.linalg.norm(f[6][:3, 3]-[x,y,z]) > .01:
        raise ValueError("Ошибка обратной кинематики")
    return q, np.concatenate((f[2][:3,3], f[4][:3,3], f[6][:3,3], f[6][:3,0])).round(4).tolist()


def playback(main, fixes, tiles):
    events, frames, stages = [], [], []
    now, last, last_q = 0., None, None
    peak = 0.

    def add(end, duration, row):
        nonlocal now, last, last_q, peak
        if last is None:
            last = end
            last_q, points = pose(*end)
            frames.append([0., *points])
        n = max(1, math.ceil(math.dist(last, end)/20))
        for i in range(1, n+1):
            point = [round(a+(b-a)*i/n, 5) for a,b in zip(last, end)]
            q, points = pose(*point)
            ratio = max(abs(a-b)/v for a,b,v in zip(q, last_q, SimArm.JOINT_VMAX))*n/duration
            if ratio > 1.0001:
                raise ValueError("Превышение скорости суставов в симуляторе")
            peak = max(peak, ratio)
            last_q = q
            frames.append([round(now+duration*i/n, 6), *points])
        last = end
        now += duration
        events.append([round(now, 6), *row])

    def travel(dest, stage):
        if last is None or last == dest:
            return
        def uv(p):
            return ((p[1]+WIDTH/2)/CELL, (p[2]-WALL_Z)/CELL)
        add(dest, math.dist(last, dest)/200, [*uv(last), *uv(dest), 0, 0, stage, -1])

    def capture(stage):
        stages.append(round(now, 6))
        for j,(x,y,X,Y) in enumerate(tiles):
            mid = ((x+X)/2, (y+Y)/2)
            center = flange(*mid, True)
            travel(center, stage)
            add(center, .38, [*mid, *mid, 0, 0, stage, j])

    def apply(rows, stage):
        stages.append(round(now, 6))
        if not rows:
            return
        prev = 0.
        for t,x,y,X,Y,dose,k in rows:
            v = (y+Y)/2 if dose else y
            start = flange(x, v, False)
            travel(start, stage)
            add(flange(X, v if dose else Y, False), t-prev, [x,y,X,Y,dose,k,stage,-1])
            prev = t

    capture(0)
    apply(main, 1)
    capture(2)
    apply(fixes, 3)
    return dict(events=events, frames=frames, stages=stages, wallZ=WALL_Z, jointLoad=round(peak*100, 1))
