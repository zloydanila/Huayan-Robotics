"""Read-only comparison of a saved object scan to its mesh. No station or hardware connection.

With --sim, use only a scan of the named SimWorld fixture. The extra checks assume the simulated
camera, default gun, horizontal table and fixed start pose. They never write a spray plan.
"""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np
import open3d as o3d

from rawshan.scan.object import mesh


def coverage(world, surface):
    """Fraction of reference samples within 5 mm of the mesh, including low walls down to z=2."""
    o3d.utility.random.seed(321)
    points = world.part_surface_points(130000)
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(surface))
    mm = scene.compute_distance(o3d.core.Tensor((points / 1000).astype(np.float32))).numpy() * 1000
    close = mm < 5
    out = {"all": round(float(close.mean() * 100), 2)}
    for axis, name in enumerate("xy"):
        values = points[:, axis]
        for side, edge in (("-", values.min()), ("+", values.max())):
            sel = np.abs(values - edge) < 0.01
            out[name + side] = round(float(close[sel].mean() * 100), 2)
    return out


START = (550., 0., 600., 180., 0., 0.)


def check_plan(plan, world, step_mm=20., trace=None):
    from rawshan.calib.collect import pose_to_T
    from rawshan.hw.arm import elfin_kinematics
    from rawshan.motion.arm_route import route_check
    from rawshan.processes.paint import collide, run
    from rawshan.processes.paint.process import DEFAULT_STORE
    from rawshan.scan.object.sim import SIM_T_FLANGE_DEPTH
    from rawshan.station.sim.arm import SimArm

    report = {}
    start = START
    cmds, _ = run.build(plan, pose_to_T(DEFAULT_STORE["gun_tcp"]), start, air=True)
    checker = collide.Checker(collide.flange_segments(DEFAULT_STORE, SIM_T_FLANGE_DEPTH), plan.points, world.table)
    report["body"] = checker.check_route(start, [c["to"] for c in cmds])
    arm = SimArm(start_pose=start)
    arm.use_kinematics(elfin_kinematics)

    def inverse(p, seed):
        q = arm.inverse_kin(p, seed, (0.,) * 6)
        if trace is not None:
            trace.append(q)
        return q

    job = route_check(run.route(cmds), inverse, start,
                      arm.read_joint_pose(), arm.read_joint_limits(), arm.read_joint_max_vel(),
                      arm.read_safety_space(), step_mm=step_mm)
    try:
        while True:
            next(job)
    except StopIteration as done:
        result = done.value
    report["ik"] = dict(worst=result["worst"], counts=dict(Counter(status for status, _ in result["statuses"])),
                        issues=result["issues"])
    return report


def simulate(folder, surface, kind, optimize=False, plot=None):
    from rawshan.processes.paint import collide, spray_path
    from rawshan.processes.paint.process import DEFAULT_STORE
    from rawshan.scan.object.model import TABLE_BAND_MM
    from rawshan.scan.object.sim import SIM_T_FLANGE_DEPTH, SimWorld

    world = {"hood": SimWorld.hood_on_table, "box": SimWorld.box_on_table,
             "low": lambda: SimWorld.box_on_table((400., 250., 50.))}[kind]()
    report = dict(scene=kind, reference_within_5mm_pct=coverage(world, surface))
    o3d.utility.random.seed(42)
    points, _ = spray_path.scan_points(str(folder), source="mesh")
    grid = spray_path.load_grid(str(folder / "grid.npz"))
    fit = collide.planner_fit(DEFAULT_STORE, SIM_T_FLANGE_DEPTH, world.table)
    plan = spray_path.plan_spray(points[points[:, 2] > TABLE_BAND_MM], table=world.table, grid=grid, fit=fit)
    if not any(w.spray for w in plan.waypoints):
        raise ValueError("нет участков для распыления")
    report.update(check_plan(plan, world, step_mm=5. if optimize else 20.))
    if optimize:
        from experiments.paint.orientation import compare
        report["search"] = compare(plan, fit, world, check_plan, plot)
    return report


def audit(folder, kind=None, optimize=False, plot=None):
    cloud = o3d.io.read_point_cloud(str(folder / "model.ply"))
    if not len(cloud.points) or not np.isfinite(np.asarray(cloud.points)).all():
        raise ValueError("облако пустое или содержит некорректные точки")
    result = dict(folder=str(folder), points=len(cloud.points), triangles=0)
    if not (folder / "mesh.ply").is_file() and not kind:
        return result
    surface = o3d.io.read_triangle_mesh(str(folder / "mesh.ply"))
    if not len(surface.triangles) or not np.isfinite(np.asarray(surface.vertices)).all():
        raise ValueError("нет корректной сетки")
    result.update(triangles=len(surface.triangles), **mesh.agreement(surface, cloud))
    if kind:
        result["simulation"] = simulate(folder, surface, kind, optimize, plot)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--sim", choices=("hood", "box", "low"))
    parser.add_argument("--optimize", action="store_true", help="compare poses and virtual placements (simulation only)")
    parser.add_argument("--plot", type=Path, help="write the comparison to a new PNG file")
    args = parser.parse_args()
    if args.optimize and not args.sim:
        parser.error("--optimize requires --sim")
    if args.plot and (not args.optimize or args.plot.suffix.lower() != ".png" or args.plot.exists()):
        parser.error("--plot requires --optimize and a new .png path")
    print(json.dumps(audit(args.folder, args.sim, args.optimize, args.plot), indent=2, ensure_ascii=False, allow_nan=False))
