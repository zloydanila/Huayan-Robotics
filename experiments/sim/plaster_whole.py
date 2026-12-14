"""One wall plane, overlapping views, disjoint work areas and a virtual moving lift."""
import math

import numpy as np

from experiments.sim import plaster_physics as physics
from experiments.sim.plaster_cycle import MAX_FLOW, RESPONSE
from experiments.sim.plaster_motion import pose
from experiments.sim.plaster_preview import encode
from rawshan.station.sim.arm import SimArm

CELL = 6
NX, NY = 700, 420
W, H = 140, 105  # 840 x 630 mm work areas, smaller than the 1000 x 840 mm field
PITCH = 7        # 42 mm
PARK = (565., 0., 240.)
# End-exclusive bounds in cells. Sills, lintels and jambs align with the strip grid.
DOOR = (280, 0, 420, 350)
WINDOWS = ((55, 140, 250, 336), (450, 140, 645, 336))
LAYOUTS = {"both": (DOOR, *WINDOWS), "windows": WINDOWS, "door": (DOOR,), "blank": ()}


def geometry(layout, noise):
    y,x = np.mgrid[:NY, :NX]
    u,v = (x+.5)*CELL, (y+.5)*CELL
    bed = (2.7*np.sin(u/540)*np.cos(v/410) + 1.15*np.cos(u/99)*np.sin(v/94)
           + 2.8*np.exp(-((u-2300)/390)**2-((v-1500)/320)**2) + .0013*(v-1260))
    for a,b,c,d in LAYOUTS[layout]:
        bed[b:d, a:c] = np.nan
    # Fuse overlapping registered observations. Never give either side a second dose.
    sums = np.zeros_like(bed)
    count = np.zeros_like(bed)
    rng = np.random.default_rng(216)
    stops = []
    for row,y0 in enumerate(range(0, NY, H)):
        for col in (range(NX//W) if row%2 == 0 else reversed(range(NX//W))):
            x0 = col*W
            if not np.isfinite(bed[y0:y0+H,x0:x0+W]).any():
                continue
            stops.append((x0,y0))
            area = np.s_[max(0,y0-17):y0+H+17, max(0,x0-13):x0+W+13]
            z = bed[area]
            sums[area] += z + rng.normal(0, noise*.23) + rng.normal(0, noise*.24, z.shape)
            count[area] += 1
    measured = np.divide(sums, count, out=np.full_like(bed, np.nan), where=count>0)
    return bed, measured, stops


class Track:
    """Pose relative to the moving base. The base can move only in the park pose."""
    def __init__(self):
        self.t = 0.
        self.xyz = PARK
        self.q, points = pose(*PARK)
        self.frames = [[0., *points]]
        self.peak = 0.
        self.rows = []

    def pause(self, seconds, action):
        if action != "prime" and self.xyz != PARK:
            raise ValueError("Перед перестановкой требуется парковка")
        self.t += seconds
        self.frames.append([round(self.t, 6), *self.frames[-1][1:]])
        self.rows.append([round(self.t, 6), 0, 0, 0, 0, 0, action])

    def move(self, dest, speed=175., band=None):
        length = math.dist(dest, self.xyz)
        if length == 0:
            return
        n = math.ceil(length/30)
        duration = length/speed
        for i in range(1, n+1):
            xyz = [round(a+(b-a)*i/n, 4) for a,b in zip(self.xyz, dest)]
            q, points = pose(*xyz)
            ratio = max(abs(a-b)/v for a,b,v in zip(q, self.q, SimArm.JOINT_VMAX))*n/duration
            if ratio > 1.0001:
                raise ValueError("Слишком быстрое движение в симуляторе")
            self.peak = max(self.peak, ratio)
            self.frames.append([round(self.t+duration*i/n, 6), *points])
            self.q = q
        self.xyz = dest
        self.t += duration
        self.rows.append([round(self.t, 6), *(band or (0,0,0,0,0)), "apply" if band else "travel"])


def deposit(plan, path):
    raw = np.zeros_like(plan)
    for row,v in enumerate(range(0, H, PITCH)):
        flow = 0.
        for j in range(0, W, 5):
            a,b = (j, j+5) if row%2 == 0 else (W-j, W-j-5)
            band = np.s_[v:v+PITCH, min(a,b):max(a,b)]
            cells = plan[band]
            if not np.isfinite(cells).any():
                flow = 0.
                continue
            if not np.isfinite(cells).all():
                raise ValueError("Граница проёма пересекает полосу")
            z = (v+PITCH/2-H/2)*CELL+240
            if path:
                path.move((700., (W/2-a)*CELL, z))
            thickness = float(cells.mean())
            pitch = PITCH*CELL
            speed = min(100., MAX_FLOW/(thickness*pitch))
            command = speed*thickness*pitch
            if flow == 0:
                # A primed nozzle avoids a low strip along the side of every patch.
                flow = command
                if path:
                    path.pause(.15, "prime")
            dt = 5*CELL/speed
            decay = math.exp(-dt/RESPONSE)
            mean = command + (flow-command)*(1-decay)*RESPONSE/dt
            flow = command + (flow-command)*decay
            dose = round(mean/(speed*pitch), 6)
            raw[band] = dose
            if path:
                path.move((700., (W/2-b)*CELL, z), speed, (a,v,b,v+PITCH,dose))
    if path:
        path.move(PARK)
    return raw


def edge_plan(plan, measured, plane, support, mix, rest, above):
    """Predict settlement using only the scan. Supply a small extra bead below a joint."""
    raw = deposit(plan, None)
    pred, _, _, _ = physics.finish(measured, raw, plane, CELL, mix, rest, True, PITCH*CELL, support)
    deficit = np.maximum(0., plane-measured[-PITCH:]-pred[-PITCH:])
    reserve = np.minimum(1.25, np.nansum(deficit, axis=0)*3.2/PITCH)
    trial = plan.copy()
    trial[-PITCH:] += np.where(above & (deficit[-1] > .3), reserve, 0)
    return trial


def whole(layout="both", mix="normal", rest=45, rule=True, noise=.4, seams=True):
    if layout not in LAYOUTS or mix not in physics.MIXES or rest not in physics.REST or noise not in (0,.4,1):
        raise ValueError("Недопустимый вариант стены")
    bed, measured, positions = geometry(layout, noise)
    valid = np.isfinite(bed)
    plane = round(float(np.nanpercentile(measured, 99.9))+5, 2)
    target = plane-measured
    path = Track()
    stops = []
    last = positions[0]
    laid = np.full_like(bed, np.nan)
    totals = dict.fromkeys(("feed","lost","removed","reused","retained"), 0.)
    for x,y in positions:
        start = round(path.t, 6)
        begin = len(path.rows)
        if stops:
            # Simplified platform translation and lift, followed by a registration pause.
            path.pause(CELL*math.dist((x,y), last)/85., "move")
            path.pause(4., "lock")
        last = x,y
        ready = round(path.t, 6)
        region = np.s_[y:y+H,x:x+W]
        support = valid[y-1, x:x+W] if y else None
        plan = target[region]
        if seams and rule and y+H < NY:
            plan = edge_plan(plan, measured[region], plane, support, mix, rest, valid[y+H,x:x+W])
        raw = deposit(plan, path)
        result, wet, settled, ledger = physics.finish(bed[region], raw, plane, CELL, mix, rest,
                                                      rule, PITCH*CELL, support)
        for key in totals:
            totals[key] += ledger[key]
        laid[region] = np.where(valid[region], result, np.nan)
        path.pause(rest, "flow")
        if rule:
            path.pause(H*CELL/100., "blade")
        stops.append(dict(x=x, y=y, start=start, ready=ready, end=round(path.t, 6),
                          first=begin, last=len(path.rows), wet=encode(wet), settled=encode(settled),
                          litres=round(ledger["retained"], 3)))
    if not np.array_equal(valid, np.isfinite(laid)):
        raise ValueError("В маршруте пропущена часть стены")
    error = np.abs(plane-bed-laid)
    def score(err):
        return round(float(np.mean(err<=.5)*100), 2)
    for stop in stops:
        x,y = stop["x"],stop["y"]
        block = error[y:y+H,x:x+W]
        stop["within"] = score(block[np.isfinite(block)])
    # Height difference either side of real work-area joints, ignoring openings.
    surface = bed+laid
    seams = [abs(surface[:, W::W]-surface[:, W-1:-1:W]).ravel(),
             abs(surface[H::H]-surface[H-1:-1:H]).ravel()]
    return dict(nx=NX, ny=NY, cell=CELL, w=W, h=H, wallZ=0, plane=plane, openings=LAYOUTS[layout],
                truth=encode(bed), target=encode(target), final=encode(laid), stops=stops,
                frames=path.frames, events=path.rows, jointLoad=round(path.peak*100,1),
                duration=round(path.t, 6), area=round(float(valid.sum())*CELL**2/1e6, 4),
                balance=totals, within=score(error[valid]), seam=round(float(np.nanpercentile(
                    np.concatenate(seams), 95)), 3), p95=round(float(np.nanpercentile(error, 95)), 3))
