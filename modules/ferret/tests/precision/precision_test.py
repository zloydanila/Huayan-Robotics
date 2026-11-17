"""Precision + plane-fit accuracy test, modelled on the SL Sensor paper's own
evaluation (Table 2: depth std dev across repeated static scans; Table 3/4:
deviation of a scanned flat surface from a fitted reference plane).

We don't have a metrology-grade ground truth scanner (the paper used a GOM
ATOS Core 300, ~10um accuracy) to compare against, so this is a *relative*
accuracy proxy: RANSAC-fit the best plane through our own points and report
how far they deviate from it. That measures self-consistency/flatness
error, not true geometric accuracy -- still the right question for the
robot's actual use case (is the wall flat, and how precisely can we tell).

Usage (from modules/ferret/tests/precision, using the repo-root .venv):
    ../../../../.venv/Scripts/python.exe precision_test.py
    ../../../../.venv/Scripts/python.exe precision_test.py --scans 10 --frames 30
    ../../../../.venv/Scripts/python.exe precision_test.py --no-view
"""
import argparse
import os
import sys

import numpy as np
import cv2
import open3d as o3d

_FERRET_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # modules/ferret/
sys.path.insert(0, _FERRET_DIR)  # for ferret_camera.py
sys.path.insert(0, os.path.join(_FERRET_DIR, "tests", "single_shot"))  # for single_shot_max_quality.py, plane_deviation.py

from pyorbbecsdk import OBDepthPrecisionLevel
from ferret_camera import FerretCamera
from single_shot_max_quality import average_depth_frames, denoise_depth_ir_guided, ir_confidence_mask, depth_to_points
from plane_deviation import fit_plane, signed_distances


def capture_one_depth(cam: FerretCamera, n_frames: int, warmup_seconds: float):
    """One max-quality depth capture (denoise + IR-confidence), returning the
    cleaned depth map in mm plus the color frame for point-cloud export.
    """
    depth_avg, color_bgr, ir_avg = average_depth_frames(cam, n_frames, warmup_seconds)
    depth_clean = denoise_depth_ir_guided(depth_avg, ir_avg)
    confident = ir_confidence_mask(ir_avg)
    depth_clean = depth_clean.copy()
    depth_clean[~confident] = 0
    return depth_clean, color_bgr


def apply_roi(depth: np.ndarray, roi) -> np.ndarray:
    """Zeroes out everything outside a center-cropped rectangle, so edges,
    frames, or other objects in the periphery of the frame don't get fit as
    if they were part of the target flat surface. roi is a fraction
    (0,1] of width/height kept, centered -- e.g. roi=0.5 keeps the middle
    50% of both dimensions.
    """
    if roi >= 1.0:
        return depth
    h, w = depth.shape
    keep_h, keep_w = int(h * roi), int(w * roi)
    y0, x0 = (h - keep_h) // 2, (w - keep_w) // 2
    out = np.zeros_like(depth)
    out[y0:y0 + keep_h, x0:x0 + keep_w] = depth[y0:y0 + keep_h, x0:x0 + keep_w]
    return out


def run_precision_test(cam: FerretCamera, n_scans: int, n_frames: int, warmup_seconds: float, roi: float = 1.0):
    """Replicates the paper's Table 2: repeated static scans, per-pixel depth
    std dev across the series. Camera and scene must both stay still for the
    *entire* test (all n_scans captures), not just within one capture.
    """
    h, w = cam.intrinsics.height, cam.intrinsics.width
    depth_stack = np.zeros((n_scans, h, w), dtype=np.float64)
    last_color_bgr = None

    print(f"Warming up ({warmup_seconds:.1f}s)...")
    deadline_warmup = warmup_seconds
    for i in range(n_scans):
        print(f"\n=== Scan {i + 1}/{n_scans} ===")
        depth_clean, color_bgr = capture_one_depth(cam, n_frames, warmup_seconds=0.0 if i > 0 else warmup_seconds)
        depth_stack[i] = apply_roi(depth_clean, roi).astype(np.float64)
        last_color_bgr = color_bgr

    # Only evaluate pixels valid (non-zero) in every single scan -- a pixel
    # that dropped out even once isn't comparable across the series.
    valid_everywhere = np.all(depth_stack > 0, axis=0)
    n_valid = valid_everywhere.sum()
    if n_valid == 0:
        print("No pixel was valid across all scans -- can't compute precision.")
        return None, None, last_color_bgr

    valid_depths = depth_stack[:, valid_everywhere]  # (n_scans, n_valid)
    std_per_pixel = valid_depths.std(axis=0)  # mm, since depth is stored in mm

    print(f"\n--- Precision (depth std dev across {n_scans} static scans) ---")
    print(f"Pixels valid in all {n_scans} scans: {n_valid} ({100 * n_valid / (h * w):.1f}% of frame)")
    print(f"  mean std dev: {std_per_pixel.mean():.3f} mm")
    print(f"  max std dev:  {std_per_pixel.max():.3f} mm")
    print(f"  median:       {np.median(std_per_pixel):.3f} mm")
    print(f"  p95:          {np.percentile(std_per_pixel, 95):.3f} mm")
    print("(SL Sensor paper, Table 2, for reference: mean 0.070mm / max 0.251mm;"
          " Azure Kinect mean 0.256mm / max 1.059mm; RealSense L515 mean 0.470mm / max 0.996mm)")

    # Full-resolution std dev map (0 where not valid-everywhere) for the heatmap view.
    std_map = np.zeros((h, w), dtype=np.float64)
    std_map[valid_everywhere] = std_per_pixel

    # Mean depth across the series, for the accuracy/plane-fit test below --
    # the time-averaged geometry is the best estimate we have of the true
    # static scene.
    mean_depth = np.zeros((h, w), dtype=np.float32)
    mean_depth[valid_everywhere] = valid_depths.mean(axis=0).astype(np.float32)

    return mean_depth, std_map, last_color_bgr


def run_accuracy_proxy(mean_depth: np.ndarray, intr, distance_threshold_m: float = 0.01):
    """Replicates the spirit of the paper's roughness/ESD test (Table 3):
    fit the best plane through the points and report how far they deviate
    from it. Without a true ground-truth scanner this measures
    self-consistency (how flat the measured surface looks), not absolute
    accuracy against an external reference -- still directly useful for the
    robot's wall-alignment use case.
    """
    pcd = depth_to_points(mean_depth, intr, depth_trunc_m=4.0)
    if len(pcd.points) < 100:
        print("Too few points for a plane fit.")
        return None, None, None

    plane_model, inliers, outliers = fit_plane(pcd, distance_threshold=distance_threshold_m)
    points = np.asarray(pcd.points)
    dist_mm = signed_distances(points, plane_model) * 1000.0

    a, b, c, d = plane_model
    print(f"\n--- Accuracy proxy (deviation from best-fit plane) ---")
    print(f"Plane: {a:.5f}x + {b:.5f}y + {c:.5f}z + {d:.5f} = 0")
    print(f"Inliers within {distance_threshold_m * 1000:.1f}mm: "
          f"{len(inliers.points)} / {len(pcd.points)} ({100 * len(inliers.points) / len(pcd.points):.1f}%)")
    print(f"  mean:   {dist_mm.mean():+.3f} mm")
    print(f"  std (ESD): {dist_mm.std():.3f} mm   (paper's ESD metric, Table 3; their GOM reference: 0.008-0.146mm)")
    print(f"  p05/p95: {np.percentile(dist_mm, 5):+.2f} / {np.percentile(dist_mm, 95):+.2f} mm")
    return pcd, plane_model, dist_mm


def show_std_heatmap(std_map_mm: np.ndarray, max_mm: float = 2.0):
    clipped = np.clip(std_map_mm, 0, max_mm)
    norm = cv2.normalize(clipped, None, 0, 255, cv2.NORM_MINMAX, dtype=cv2.CV_8U)
    heat = cv2.applyColorMap(norm, cv2.COLORMAP_JET)
    heat[std_map_mm == 0] = [0, 0, 0]
    cv2.imshow(f"Precision: depth std dev per pixel (0-{max_mm:.1f}mm, blue=stable/red=noisy)", heat)
    print("Press any key on the heatmap window to close it.")
    cv2.waitKey(0)
    cv2.destroyAllWindows()


def show_deviation_cloud(pcd: o3d.geometry.PointCloud, dist_mm: np.ndarray):
    abs_dist = np.abs(dist_mm)
    cap = max(np.percentile(abs_dist, 98), 1e-6)
    heat = np.clip(abs_dist / cap, 0, 1)
    colors = np.zeros((len(dist_mm), 3))
    colors[:, 0] = heat
    colors[:, 1] = 1.0 - heat
    colors[:, 2] = 0.1
    view = o3d.geometry.PointCloud()
    view.points = pcd.points
    view.colors = o3d.utility.Vector3dVector(colors)
    o3d.visualization.draw_geometries(
        [view], window_name=f"Accuracy proxy: plane deviation (green=flat, red>={cap:.1f}mm)",
        width=1280, height=800,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scans", type=int, default=10, help="Number of repeated static scans (paper used 10)")
    parser.add_argument("--frames", type=int, default=30, help="Depth frames averaged per scan")
    parser.add_argument("--warmup-seconds", type=float, default=8.0, help="Projector warmup before the first scan")
    parser.add_argument("--plane-threshold", type=float, default=0.005,
                         help="RANSAC inlier distance in metres for the accuracy-proxy plane fit (default 5mm)")
    parser.add_argument("--roi", type=float, default=1.0,
                         help="Fraction (0,1] of the frame to keep, center-cropped -- use e.g. 0.5 to "
                              "exclude edges/objects/frame borders from the target flat surface "
                              "(the paper's precision test used a dedicated flat target filling the frame)")
    parser.add_argument("--no-view", action="store_true", help="Skip opening the heatmap/3D viewers")
    parser.add_argument("--save-raw", type=str, default=None,
                         help="Save raw per-pixel arrays (std_map, dist_mm, mean_depth) to an .npz "
                              "file for later offline plotting/reporting")
    args = parser.parse_args()

    with FerretCamera(depth_precision=OBDepthPrecisionLevel.ZERO_POINT_ZERO_FIVE_MM) as cam:
        print(f"Connected: {cam.device_name()}")
        print(f"Intrinsics: {cam.intrinsics}")
        print(f"\nPoint the camera at a flat static surface filling the frame (no edges/other")
        print(f"objects -- use --roi to crop them out if unavoidable) and keep BOTH camera and")
        print(f"scene completely still for all {args.scans} scans ({args.scans} x ~{args.frames / 30:.1f}s).\n")

        mean_depth, std_map, color_bgr = run_precision_test(cam, args.scans, args.frames, args.warmup_seconds, args.roi)
        intr = cam.intrinsics

    if mean_depth is None:
        return

    pcd, plane_model, dist_mm = run_accuracy_proxy(mean_depth, intr, args.plane_threshold)

    if args.save_raw:
        valid_mask = std_map > 0
        save_kwargs = dict(
            std_map=std_map, mean_depth=mean_depth, valid_mask=valid_mask,
            roi=args.roi, scans=args.scans, frames=args.frames,
            plane_threshold=args.plane_threshold,
        )
        if dist_mm is not None:
            save_kwargs["dist_mm"] = dist_mm
            save_kwargs["plane_model"] = np.array(plane_model)
        np.savez_compressed(args.save_raw, **save_kwargs)
        print(f"\nRaw data saved to {args.save_raw}")

    if not args.no_view:
        show_std_heatmap(std_map)
        if pcd is not None:
            show_deviation_cloud(pcd, dist_mm)


if __name__ == "__main__":
    main()
