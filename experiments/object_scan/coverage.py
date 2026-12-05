r"""Coverage of the part scan in the simulator (rawshan/scan/object/sim.py), per face: the top, every side
wall and the lowest 2 cm of the walls next to the table; shots, closest air to the table / real part.
No robot -- for comparing changes to the planner:

    .\.venv\Scripts\python.exe experiments\object_scan\coverage.py            # all parts
    .\.venv\Scripts\python.exe experiments\object_scan\coverage.py low hood   # some of them
"""
import argparse
import sys
import tempfile
import time

import numpy as np

from rawshan.scan.object.job import ObjectScanJob
from rawshan.scan.object.sim import SimWorld, SimIO

PARTS = {
    "box": lambda: SimWorld.box_on_table(),                                    # 40 x 25 x 12 cm
    "low": lambda: SimWorld.box_on_table(size=(400.0, 250.0, 60.0)),           # 40 x 25 x 6 cm: low walls
    "flat": lambda: SimWorld.box_on_table(size=(300.0, 200.0, 40.0)),          # 30 x 20 x 4 cm
    "step": lambda: SimWorld.step_on_table(),
    "hood": lambda: SimWorld.hood_on_table(),                                  # walls 5 cm at the sides
}


def run(world, timeout=900):
    io = SimIO(world)
    start = io.pose()
    job = ObjectScanJob(io, world.table, io.T_flange_depth, tempfile.mkdtemp(prefix="rawshan_cov_"))
    t0 = time.monotonic()
    while not job.done and time.monotonic() - t0 < timeout:
        job.tick()
        if job.phase in ("cloud", "think", "saving"):
            time.sleep(0.002)
    return job, io, start, time.monotonic() - t0


def faces(world, model_pts, tol=5.0):
    """{face: (share covered, n)} -- top = facing up, walls by their outward side; low = the lowest 2 cm."""
    import open3d as o3d
    pts, nrm = [], []
    for m, is_part in world.meshes:
        if is_part:
            m = o3d.geometry.TriangleMesh(m)
            m.compute_triangle_normals()
            pc = m.sample_points_uniformly(40000, use_triangle_normal=True)
            pts.append(np.asarray(pc.points))
            nrm.append(np.asarray(pc.normals))
    P, N = np.vstack(pts), np.vstack(nrm)
    keep = P[:, 2] > 2.0
    P, N = P[keep], N[keep]
    d = np.asarray(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P)).compute_point_cloud_distance(
        o3d.geometry.PointCloud(o3d.utility.Vector3dVector(model_pts))))
    ok = d < tol
    side = np.abs(N[:, 2]) < 0.5
    out = {"all": ok, "top": ok[N[:, 2] >= 0.5]}
    for name, ax, sg in (("x-", 0, -1), ("x+", 0, 1), ("y-", 1, -1), ("y+", 1, 1)):
        out[name] = ok[side & (N[:, ax] * sg > 0.7)]
    out["walls"] = ok[side]
    out["low2cm"] = ok[side & (P[:, 2] < 20.0)]
    return {k: (float(v.mean()) if len(v) else float("nan"), int(len(v))) for k, v in out.items()}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("parts", nargs="*", default=list(PARTS))
    a = ap.parse_args()
    sys.path.insert(0, "tests")
    from test_object_scan import _clearance
    cols = ["all", "top", "walls", "x-", "x+", "y-", "y+", "low2cm"]
    print(f"{'part':6} {'shots':>5} {'s':>4} " + " ".join(f"{c:>6}" for c in cols) + "  air:part table")
    for name in a.parts:
        world = PARTS[name]()
        job, io, start, sec = run(world)
        f = faces(world, job.model.pts)
        dp, dt = _clearance(world, io, start)
        print(f"{name:6} {job.shots:5d} {sec:4.0f} " + " ".join(f"{100 * f[c][0]:6.1f}" for c in cols) +
              f"  {dp:5.0f} {dt:5.0f}   {job.reason[:70]}", flush=True)


if __name__ == "__main__":
    main()
