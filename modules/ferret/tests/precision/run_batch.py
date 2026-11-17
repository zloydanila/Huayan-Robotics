"""Runs a batch of precision_test.py trials (multiple ROI values, multiple
repeats each) against one open camera session -- avoids re-paying the
projector warmup for every single run -- with full console progress output,
then writes a summary table (markdown) once everything finishes.

Usage (from modules/ferret/tests/precision, using the repo-root .venv):
    ../../../../.venv/Scripts/python.exe run_batch.py
    ../../../../.venv/Scripts/python.exe run_batch.py --rois 0.1 0.3 0.5 0.7 --repeats 3 --frames 60
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))  # for precision_test.py
_FERRET_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, _FERRET_DIR)
sys.path.insert(0, os.path.join(_FERRET_DIR, "tests", "single_shot"))

from pyorbbecsdk import OBDepthPrecisionLevel
from ferret_camera import FerretCamera
from precision_test import run_precision_test, run_accuracy_proxy


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rois", type=float, nargs="+", default=[0.1, 0.3, 0.5, 0.7])
    parser.add_argument("--repeats", type=int, default=3, help="Repeats per ROI value")
    parser.add_argument("--scans", type=int, default=10, help="Static scans per precision_test run")
    parser.add_argument("--frames", type=int, default=60, help="Depth frames averaged per scan")
    parser.add_argument("--warmup-seconds", type=float, default=2.0,
                         help="Projector warmup before the FIRST run only (camera stays open for the whole batch)")
    parser.add_argument("--plane-threshold", type=float, default=0.005)
    parser.add_argument("--distance-mm", type=float, default=None,
                         help="Measured camera-to-surface distance in mm for this batch (manual input, "
                              "not read from the sensor) -- tagged into filenames/summary so multiple "
                              "batches at different distances can be compared")
    parser.add_argument("--raw-dir", type=str, default="raw_data")
    parser.add_argument("--summary-out", type=str, default="batch_summary.md")
    args = parser.parse_args()

    os.makedirs(args.raw_dir, exist_ok=True)

    total_runs = len(args.rois) * args.repeats
    scan_time_s = args.scans * (args.frames / 30.0)
    print(f"План батча: {len(args.rois)} значений ROI x {args.repeats} повторов = {total_runs} прогонов")
    print(f"Каждый прогон: {args.scans} сканов x {args.frames} кадров (~{scan_time_s:.0f}с на захват, "
          f"плюс denoise/plane-fit -- ожидаемо ~{scan_time_s + 15:.0f}-{scan_time_s + 40:.0f}с на прогон)")
    print(f"Грубая оценка всего времени: {total_runs} x ~{scan_time_s + 25:.0f}с ~= {total_runs * (scan_time_s + 25) / 60:.0f} мин\n")

    results = []
    batch_start = time.time()
    run_idx = 0

    with FerretCamera(depth_precision=OBDepthPrecisionLevel.ZERO_POINT_ZERO_FIVE_MM) as cam:
        print(f"Подключено: {cam.device_name()}")
        print(f"Intrinsics: {cam.intrinsics}\n")
        if args.distance_mm is not None:
            print(f"Дистанция до поверхности: {args.distance_mm:.0f} мм\n")

        dist_tag = f"dist{args.distance_mm:.0f}mm_" if args.distance_mm is not None else ""

        for roi in args.rois:
            for repeat in range(1, args.repeats + 1):
                run_idx += 1
                run_label = f"{dist_tag}roi_{roi}_run{repeat}"
                elapsed_total = time.time() - batch_start
                avg_per_run = elapsed_total / (run_idx - 1) if run_idx > 1 else None
                remaining_runs = total_runs - run_idx + 1
                eta_str = f", ост. ~{avg_per_run * remaining_runs / 60:.1f} мин" if avg_per_run else ""
                print(f"{'=' * 70}")
                print(f"ПРОГОН {run_idx}/{total_runs}: ROI={roi}, повтор {repeat}/{args.repeats} "
                      f"[прошло {elapsed_total / 60:.1f} мин{eta_str}]")
                print(f"{'=' * 70}")

                run_start = time.time()
                warmup = args.warmup_seconds if run_idx == 1 else 0.0
                mean_depth, std_map, _ = run_precision_test(cam, args.scans, args.frames, warmup, roi)

                if mean_depth is None:
                    print(f"ПРОГОН {run_idx} ПРОВАЛЕН: нет валидных пикселей.")
                    results.append(dict(roi=roi, repeat=repeat, ok=False))
                    continue

                pcd, plane_model, dist_mm = run_accuracy_proxy(mean_depth, cam.intrinsics, args.plane_threshold)
                run_elapsed = time.time() - run_start

                valid_mask = std_map > 0
                std_valid = std_map[valid_mask]
                raw_path = os.path.join(args.raw_dir, f"{run_label}.npz")
                save_kwargs = dict(std_map=std_map, mean_depth=mean_depth, valid_mask=valid_mask,
                                    roi=roi, scans=args.scans, frames=args.frames,
                                    distance_mm=args.distance_mm if args.distance_mm is not None else -1)
                if dist_mm is not None:
                    save_kwargs["dist_mm"] = dist_mm
                    save_kwargs["plane_model"] = np.array(plane_model)
                np.savez_compressed(raw_path, **save_kwargs)

                result = dict(
                    roi=roi, repeat=repeat, ok=True,
                    n_valid=int(valid_mask.sum()), pct_valid=100 * valid_mask.sum() / valid_mask.size,
                    mean_std=float(std_valid.mean()), median_std=float(np.median(std_valid)),
                    p95_std=float(np.percentile(std_valid, 95)), max_std=float(std_valid.max()),
                    esd=float(dist_mm.std()) if dist_mm is not None else None,
                    run_seconds=run_elapsed, raw_path=raw_path,
                )
                results.append(result)
                print(f"ПРОГОН {run_idx} завершён за {run_elapsed:.0f}с: mean_std={result['mean_std']:.3f}мм "
                      f"max_std={result['max_std']:.3f}мм ESD={result['esd']:.3f}мм\n")

    total_elapsed = time.time() - batch_start
    print(f"\nБатч завершён за {total_elapsed / 60:.1f} мин ({run_idx}/{total_runs} прогонов выполнено).")

    _write_summary(results, args, total_elapsed, args.summary_out)
    print(f"Сводка записана в {args.summary_out}")


def _write_summary(results, args, total_elapsed, out_path):
    lines = []
    lines.append("# Результаты батча тестов точности\n")
    dist_line = f"Дистанция: {args.distance_mm:.0f} мм. " if args.distance_mm is not None else ""
    lines.append(f"{dist_line}Сканов на прогон: {args.scans}, кадров на скан: {args.frames}, "
                  f"порог RANSAC-плоскости: {args.plane_threshold * 1000:.1f}мм. "
                  f"Общее время батча: {total_elapsed / 60:.1f} мин.\n")
    lines.append("| ROI | Прогон | Валидных px | % кадра | Mean std | Median | p95 | Max std | ESD |")
    lines.append("|---|---|---:|---:|---:|---:|---:|---:|---:|")
    for r in results:
        if not r.get("ok"):
            lines.append(f"| {r['roi']} | {r['repeat']} | ПРОВАЛ | | | | | | |")
            continue
        esd_str = f"{r['esd']:.3f}" if r["esd"] is not None else "-"
        lines.append(
            f"| {r['roi']} | {r['repeat']} | {r['n_valid']} | {r['pct_valid']:.1f}% | "
            f"{r['mean_std']:.3f} | {r['median_std']:.3f} | {r['p95_std']:.3f} | "
            f"{r['max_std']:.3f} | {esd_str} |"
        )

    lines.append("\n## Усреднение по ROI (среднее по повторам)\n")
    lines.append("| ROI | Mean std (ср.) | Max std (ср.) | ESD (ср.) |")
    lines.append("|---|---:|---:|---:|")
    by_roi = {}
    for r in results:
        if not r.get("ok"):
            continue
        by_roi.setdefault(r["roi"], []).append(r)
    for roi, runs in sorted(by_roi.items()):
        mean_std_avg = np.mean([r["mean_std"] for r in runs])
        max_std_avg = np.mean([r["max_std"] for r in runs])
        esd_vals = [r["esd"] for r in runs if r["esd"] is not None]
        esd_avg = np.mean(esd_vals) if esd_vals else float("nan")
        lines.append(f"| {roi} | {mean_std_avg:.3f} | {max_std_avg:.3f} | {esd_avg:.3f} |")

    with open(out_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
