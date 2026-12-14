"""Generate paint previews from simulated scans. Never connects to a station or writes a motion plan."""
import base64
from dataclasses import replace
import gzip
import json
from pathlib import Path

import numpy as np

from experiments.paint import audit_scan, orientation as opt
from rawshan.hw.arm import elfin_kinematics as kin
from rawshan.processes.paint import collide, run, spray_path as sp
from rawshan.processes.paint.process import DEFAULT_STORE
from rawshan.scan.object.sim import SIM_T_FLANGE_DEPTH, SimWorld

FIXTURES = Path(__file__).with_name("fixtures")
SCENES = {"hood": SimWorld.hood_on_table, "box": SimWorld.box_on_table,
          "low": lambda: SimWorld.box_on_table((400., 250., 50.))}
DEFAULTS = dict(standoff=180, fan=180, overlap=50, speed=250, flow=150)


def pack_scan(folder, name):
    """Freeze the same mesh sampling as audit_scan so the demo can run without the raw shots."""
    import open3d as o3d
    from rawshan.scan.object.model import TABLE_BAND_MM
    o3d.utility.random.seed(42)
    points, src = sp.scan_points(str(folder), source="mesh")
    if src != "mesh":
        raise ValueError("Нужна сетка симулятора")
    grid = sp.load_grid(str(folder / "grid.npz"))
    np.savez_compressed(FIXTURES / (name + ".npz"), points=points[points[:, 2] > TABLE_BAND_MM],
                        s=grid.s, lo=grid.lo, res=grid.res)


def surface(world):
    """Separate grids on each face. Duplicate sharp edges so film never bleeds round a corner."""
    mesh, = [m for m, is_part in world.meshes if is_part]
    vertices = np.asarray(mesh.vertices)
    lo, hi = vertices.min(0), vertices.max(0)
    # Raycast the actual reference mesh vertically, just inside the boundary.
    import open3d as o3d
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    x, y = [np.linspace(a, b, int(np.ceil((b-a)/6))+1) for a, b in zip(lo[:2], hi[:2])]
    xx, yy = np.meshgrid(x, y)
    rays = np.zeros(xx.shape + (6,), np.float32)
    rays[..., 0] = xx.clip(x[0]+.01, x[-1]-.01)
    rays[..., 1] = yy.clip(y[0]+.01, y[-1]-.01)
    rays[..., 2], rays[..., 5] = 500, -1
    zz = 500 - scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
    if not np.isfinite(zz).all():
        raise ValueError("Разрыв поверхности")
    top = np.stack((xx, yy, zz), -1)
    dy, dx = np.gradient(top, axis=(0, 1))
    grids = [(top, opt._unit(np.cross(dx, dy)))]
    for edge, n in [(top[0], [0, -1, 0]), (top[-1], [0, 1, 0]),
                    (top[:, 0], [-1, 0, 0]), (top[:, -1], [1, 0, 0])]:
        z = np.linspace(0, 1, int(np.ceil(edge[:, 2].max()/6))+1)
        wall = np.tile(edge, (len(z), 1, 1))
        wall[..., 2] *= z[:, None]
        grids.append((wall, np.broadcast_to(n, wall.shape)))
    return (np.vstack([v.reshape(-1, 3) for v, _ in grids]),
            np.vstack([v.reshape(-1, 3) for _, v in grids]), [list(v.shape[:2]) for v, _ in grids])


def _pose(q):
    frames = kin.joint_frames(q)
    # Elbow, wrist, flange, flange X axis. No controller commands or joint targets in preview data.
    return np.concatenate([frames[2][:3, 3], frames[4][:3, 3], frames[6][:3, 3], frames[6][:3, 0]]).round(5).tolist()


def _timeline(plan, fit, trace, pts, normals):
    """Map the very IK samples used in route_check to moves. Store wet-film increments in 0.01 µm."""
    from rawshan.scan import scan_region as sr
    start = audit_scan.START
    cmds, _ = run.build(plan, fit.X, start, air=True)
    prev, at, now = start, 1, 0.
    frames = [[0., *_pose(trace[0])]]
    moves, wet = [], []
    for c in cmds:
        end = c["to"]
        distance = float(np.linalg.norm(np.subtract(prev[:3], end[:3])))
        count = max(1, int(np.ceil(distance / 5.)), int(np.ceil(sr.rotation_diff_deg(prev, end) / sr.REACH_STEP_DEG)))
        duration = max(.001, distance / c["speed"])
        for j in range(count):
            frames.append([round(now + duration * (j+1)/count, 6), *_pose(trace[at+j])])
        at += count
        index = c["wp"]
        w = plan.waypoints[index] if index >= 0 else None
        row = -1
        if w is not None and w.spray:
            row = len(wet)
            one = replace(plan, waypoints=plan.waypoints[index-1:index+1])
            film = sp.simulate_film(one, pts, normals)
            wet.append(np.clip(np.rint(film * 100), 0, 65535).astype("<u2"))
        now += duration
        moves.append([round(now, 6), row, w.patch if w else -1, w.stripe if w else -1, round(c["speed"], 1)])
        prev = end
    if at != len(trace) or len(wet) != sum(bool(w.spray) for w in plan.waypoints):
        raise ValueError("Неполная последовательность кадров")
    return dict(frames=frames, moves=moves, increments=base64.b64encode(np.array(wet).tobytes()).decode("ascii"))


def compute(name, params, progress=lambda stage: None):
    world = SCENES[name]()
    source = FIXTURES / (name + ".npz")
    settings = sp.SpraySettings(standoff_mm=params["standoff"], fan_width_mm=params["fan"],
                                overlap=params["overlap"]/100., speed_mm_s=params["speed"], flow_ml_min=params["flow"])
    progress("Строю полосы распыления")
    fit = collide.planner_fit(DEFAULT_STORE, SIM_T_FLANGE_DEPTH, world.table)
    with np.load(source) as z:
        original = sp.plan_spray(z["points"], settings, table=world.table, grid=sp.load_grid(source), fit=fit)
    if not any(w.spray for w in original.waypoints):
        raise ValueError("Не удалось построить полосы")
    progress("Сравниваю наклоны и положения детали")
    options = [opt.candidates(original, i, fit) for i, patch in enumerate(original.patches) if patch.stripes]
    trials = opt.placements(options, True)
    fixed = next(t for t in trials if t[1] == (550, 0))
    scene, reference, normal = opt._truth(world)
    points, normals, grids = surface(world)
    result = dict(name=name, settings=params, grids=grids, vertices=points.round(3).tolist(),
                  target=settings.wet_film_um(), trials=len(trials), variants={})
    for key, trial, title in [("best", trials[0], "Автоподбор"), ("fixed", fixed, "На месте"),
                              ("original", None, "Исходный путь")]:
        progress(f"{title} · проверяю кинематику и зазоры")
        xy = trial[1] if trial else (550, 0)
        shift = np.array([xy[0]-550, xy[1], 0])
        plan = opt.assemble(original, options, trial, fit) if trial else original
        trace = []
        check = audit_scan.check_plan(plan, world, step_mm=5., trace=trace)
        geometry = opt._verify_geometry(plan, fit, scene, shift)
        blocked = check["ik"]["worst"] == "bad" or not check["body"]["ok"] or not geometry["ok"]
        progress(f"{title} · считаю толщину покрытия")
        film = sp.simulate_film(plan, reference + shift, normal) / result["target"]
        layer = sp.simulate_film(plan, points + shift, normals)
        data = dict(centre=xy, blocked=blocked, clearance=geometry, ik=check["ik"], body=check["body"],
                    coverage=round(float(((film > .7) & (film < 1.4)).mean()*100), 2),
                    # Reference surface samples are uniform in area. Counting mesh vertices instead
                    # would give sharp edges and short walls too much weight.
                    bands=[dict(width=w, thin=round(float((film < 1-w/100).mean()*100), 2),
                                thick=round(float((film > 1+w/100).mean()*100), 2),
                                inside=round(float((abs(film-1) <= w/100).mean()*100), 2))
                           for w in (5, 10, 20)],
                    film=layer.round(2).tolist(), stats=plan.stats(),
                    path=[[*(w.pos.round(2).tolist()), int(w.spray)] for w in plan.waypoints])
        if not blocked:
            data.update(_timeline(plan, fit, trace, points + shift, normals))
        result["variants"][key] = data
    return gzip.compress(json.dumps(result, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode(),
                         compresslevel=5, mtime=0)


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", choices=SCENES)
    parser.add_argument("--scan", type=Path, help="update input from a SimWorld scan")
    args = parser.parse_args()
    if args.scan:
        pack_scan(args.scan, args.scene)
    output = FIXTURES / (args.scene + ".json.gz")
    temporary = output.with_suffix(".tmp")
    temporary.write_bytes(compute(args.scene, DEFAULTS, print))
    temporary.replace(output)
