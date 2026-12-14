"""Offline material accounting on the station's synthetic wall, without a motion channel."""
import base64
from functools import lru_cache
import math

import numpy as np

from rawshan.processes.plaster import trajectory as tr
from rawshan.processes.plaster.fill_plan import compute_fill_plan
from rawshan.station.sim import world

CELL = 2
WIDTH, HEIGHT = 1000, 840


@lru_cache(maxsize=1)
def sample_wall():
    """Sample the simulation mesh at cell centres. This is ideal depth, not a sensor measurement."""
    import open3d as o3d
    u, v = np.meshgrid(np.arange(CELL/2, WIDTH, CELL)-WIDTH/2,
                       np.arange(CELL/2, HEIGHT, CELL)+400-HEIGHT/2)
    rays = np.zeros((*u.shape, 6), np.float32)
    rays[..., 1], rays[..., 2], rays[..., 3] = u, v, 1
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(world._wall_mesh()))
    relief = world.WALL_X_MM - scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
    if not np.isfinite(relief).all():
        raise ValueError("Разрыв эталонной стены")
    error = np.abs(relief-world.wall_relief(u, v))
    return relief, round(float(np.percentile(error, 95)), 4)


def encode(grid):
    """Signed hundredths of a millimetre in little endian. Missing cells use -32768."""
    values = np.where(np.isfinite(grid), np.rint(grid*100), -32768).astype("<i2")
    return base64.b64encode(values.tobytes()).decode("ascii")


def simulate(target, route, constant=False, samples=None):
    """Integrate actual stroke samples over their effective bands; skip holes and dry transfers.

    Each event describes end time, x0, y0, x1, y1, deposited mm and pass number.
    Coordinates are cell boundaries. At a reversal x1 < x0. Each band is credited
    once at the planner's pitch, so nominal overlap does not double the material.
    """
    dt, events, previous = 0., [], None
    laid = np.zeros_like(target, dtype=float)
    valid = np.isfinite(target)
    pitch = route["pitch_mm"]
    du = route["sample_mm"]
    if any(not (size/CELL).is_integer() for size in (pitch, du)):
        raise ValueError("Шаг полос должен быть кратным размеру ячейки")
    for run in route["passes"]:
        k = run["pass"]
        for stroke in run["strokes"]:
            pts = stroke["pts"]
            sign = 1 if pts[-1][0] >= pts[0][0] else -1
            v = stroke["v"]
            feed = samples(stroke) if samples else None
            for (u, thickness, _), speed in zip(pts, stroke["speeds"]):
                x0 = round((u-sign*du/2)/CELL)
                x1 = round((u+sign*du/2)/CELL)
                y0 = round((v-pitch/2)/CELL)
                y1 = round((v+pitch/2)/CELL)
                start = (x0, v/CELL)
                if previous is not None and previous != start:
                    dt += math.dist(previous, start)*CELL/route["travel_mm_s"]
                    events.append([round(dt, 6), *previous, *start, 0, k])
                if feed is not None:
                    speed, thickness = next(feed)
                elif constant:
                    thickness = route["pass_mm"] * route["speed_mm_s"] / speed
                else:
                    speed = route["speed_mm_s"]
                dt += du/speed
                amount = round(thickness, 6)
                events.append([round(dt, 6), x0, y0, x1, y1, amount, k])
                laid[y0:y1, min(x0,x1):max(x0,x1)] += amount
                previous = (x1, v/CELL)
    laid[~valid] = np.nan
    return events, laid


def preview(layer=5, width=60, limit=10, opening=False, constant=False):
    if layer not in (2, 5, 10) or width not in tr.WIDTHS_MM or limit not in tr.PASSES_MM:
        raise ValueError("Параметры слоя вне диапазона")
    relief, error = sample_wall()
    h = relief.copy()
    if opening:
        h[115:265, 300:400] = np.nan
    plan = compute_fill_plan(h, CELL, layer)
    target = plan["thickness_mm"]
    route = tr.plan_trajectory(target, (0, WIDTH, 0, HEIGHT), CELL, width, limit, level_map=plan["level_map"])
    events, laid = simulate(target, route, constant)
    residual = target-laid
    valid = np.isfinite(target)
    def litres(grid):
        return round(float(np.nansum(grid))*CELL**2/1e6, 4)
    return dict(nx=target.shape[1], ny=target.shape[0], cell=CELL,
                target=encode(target), relief=encode(np.where(valid,h,np.nan)), events=events,
                planned=litres(target), deposited=litres(laid), missing=litres(residual.clip(min=0)),
                excess=litres((-residual).clip(min=0)), area=plan["area_m2"], passes=route["n_passes"],
                strokes=route["n_strokes"], pitch=route["pitch_mm"], wait=route["wait_s"],
                error=error, peak=plan["t_max_mm"], p95=round(float(np.nanpercentile(abs(residual),95)),3),
                within=round(float((abs(residual[valid]) <= .5).mean())*100,2))
