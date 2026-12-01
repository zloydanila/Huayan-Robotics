"""Calibrates the camera's fixed depth pattern (see ../depth_pattern.py) from
ordinary grid scans already on disk, and saves it to depth_pattern.npz -- from
then on every scan subtracts it from each frame before building the cloud.

Any complete grid scan with saved shots works (plywood, wall, ...): the
surface cancels out, only frame-to-frame disagreement in the overlaps is used.
More scans and DIFFERENT grid steps (65% and 50% overlap) = better.

Checks itself: fits on all scans except one, tests on the one left out, for
every scan ("leave-one-out"), and prints how much the overlap disagreement
drops on scans the fit did NOT see. Saves only if it helps.

Usage (from the repo root):
    .\\.venv\\Scripts\\python.exe experiments\\wall_scan\\calibrate_depth_pattern.py            (all usable scans)
    .\\.venv\\Scripts\\python.exe experiments\\wall_scan\\calibrate_depth_pattern.py RUN RUN ...
"""
import argparse
import json
import os
import sys
import logging
import time

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _HERE)
import offline_restitch_grid as R  # noqa: E402
from rawshan.scan.pose_graph_stitch import stitch_serpentine_grid_parallel  # noqa: E402
from rawshan.scan.scan_region import GridPlan  # noqa: E402
from rawshan.scan import seam_adjust as SA  # noqa: E402
from rawshan.hw.camera import depth_pattern as DP  # noqa: E402

from rawshan.core.paths import RUNS_DIR  # noqa: E402
logging.getLogger("pose_graph_stitch").setLevel(logging.ERROR)


def usable_runs():
    out = []
    for name in sorted(os.listdir(RUNS_DIR)):
        d = os.path.join(RUNS_DIR, name)
        plan_path = os.path.join(d, "scan_plan.json")
        if not os.path.isfile(plan_path) or not os.path.isfile(os.path.join(d, "shot_01", "meta.json")):
            continue
        p = json.load(open(plan_path, encoding="utf-8"))["plan"]
        n = p["cols"] * p["rows"]
        if n >= 4 and all(os.path.isfile(os.path.join(d, f"shot_{i:02d}", "depth_mm.npy")) for i in range(1, n + 1)):
            out.append(name)
    return out


def observations_for_run(run: str):
    """Overlap equations of one scan, from RAW depth (no pattern applied)."""
    run_dir = os.path.join(RUNS_DIR, run)
    data = json.load(open(os.path.join(run_dir, "scan_plan.json"), encoding="utf-8"))
    p, dist = data["plan"], data["calibration"]["distance"]
    plan = GridPlan(**{k: p[k] for k in ("x_axis", "y_axis", "x_sign", "y_sign", "cols", "rows", "step_x_mm",
                                         "step_y_mm", "span_x_mm", "span_y_mm")}, start_pose=tuple(p["start_pose"]))
    planned = plan.waypoints()
    clouds, poses = [], []
    for i in range(plan.frames):
        pcd, _, pose, _, intr = R.load_shot(os.path.join(run_dir, f"shot_{i + 1:02d}"), planned[i])
        clouds.append(pcd); poses.append(pose)
    _, abs_poses = stitch_serpentine_grid_parallel(
        clouds, poses, rows=plan.rows, cols=plan.cols, x_axis=plan.x_axis, x_sign=plan.x_sign,
        y_axis=plan.y_axis, dist_axis=dist["axis"], dist_sign=dist["sign"], max_workers=4, return_poses=True)
    cells, s_centers = SA.frame_cells_all(clouds, abs_poses, intr)
    ob = DP.overlap_observations(cells, s_centers)
    ob["run"] = run
    return ob


def main():
    ap = argparse.ArgumentParser(description="Калибровка постоянной волны глубины камеры по готовым сканам")
    ap.add_argument("runs", nargs="*", help="папки сканов в debug_runs (по умолчанию все подходящие)")
    ap.add_argument("--out", default=DP.PATTERN_FILE)
    args = ap.parse_args()
    runs = args.runs or usable_runs()
    if len(runs) < 3:
        raise SystemExit("Нужно хотя бы 3 полных скана с сохранёнными кадрами")
    obs = []
    for r in runs:
        t0 = time.time()
        try:
            obs.append(observations_for_run(r))
            print(f"{r}: {len(obs[-1]['hi'])} пар в перекрытиях, {obs[-1]['nf']} кадров ({time.time() - t0:.0f} с)", flush=True)
        except Exception as e:
            print(f"{r}: пропущен ({e})", flush=True)

    print("\nПроверка на сканах, которых калибровка не видела (по одному выкидываем):")
    gains = []
    for k, ob in enumerate(obs):
        pat, _ = DP.fit_pattern([o for m, o in enumerate(obs) if m != k])
        r0, p0 = DP.frame_fit_rms(ob, None)
        r1, p1 = DP.frame_fit_rms(ob, pat)
        gains.append(1.0 - p1 / p0)
        print(f"  {ob['run']}: расхождение в перекрытиях (95%) {p0:.3f} -> {p1:.3f} мм ({100 * gains[-1]:+.0f}%)", flush=True)
    med = float(np.median(gains))
    pattern, _ = DP.fit_pattern(obs)
    print(f"\nВолна камеры: {pattern.min():+.2f} … {pattern.max():+.2f} мм; медианное улучшение {100 * med:.0f}%")
    if med < 0.05:
        print("Улучшение меньше 5% -- НЕ сохраняю (оставляю как было).")
        return
    DP.save_pattern(pattern, args.out, runs=np.array(runs), saved_at=time.strftime("%Y-%m-%d %H:%M:%S"),
                    median_gain=med, distance_mm=260.0)
    print(f"Сохранено: {args.out}")


if __name__ == "__main__":
    main()
