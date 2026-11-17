"""Offline test of pose_graph_stitch.py's adaptive-GICP + loop-closure pose
graph stitcher against REAL captured depth data from a debug_runs/<timestamp>
directory -- same data source as offline_restitch_debug_run.py, so the two
can be compared directly on identical input.

No robot/camera needed, and pose_graph_stitch.py is NOT wired into
wall_scan_checkpoint1.py or the live UI -- this is purely an offline
algorithm comparison while the new approach is validated.

Usage:
    ../../../.venv/Scripts/python.exe offline_pose_graph_test.py debug_runs/20261102_222608 --rows 2 --cols 3
"""
import sys
import os
import json
import argparse
import numpy as np
import open3d as o3d

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from pose_graph_stitch import stitch_serpentine_grid  # noqa: E402

# Same fixed lens intrinsics as offline_restitch_debug_run.py -- see that
# file's comment for why this is a constant, not re-derived per run.
FX = FY = 956.2943725585938


def depth_to_points_plain(depth_mm, width, height, fx, fy, cx, cy, depth_trunc_m=4.0):
    o3d_intr = o3d.camera.PinholeCameraIntrinsic(width, height, fx, fy, cx, cy)
    depth_image = o3d.geometry.Image(depth_mm.astype(np.float32))
    return o3d.geometry.PointCloud.create_from_depth_image(
        depth_image, o3d_intr, depth_scale=1000.0, depth_trunc=depth_trunc_m)


def load_meta(run_dir, shot_n):
    with open(os.path.join(run_dir, f"shot_{shot_n:02d}", "meta.json")) as f:
        return json.load(f)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir", help="path to a debug_runs/<timestamp> directory")
    ap.add_argument("--rows", type=int, required=True, help="grid rows (y_steps) the run was captured with")
    ap.add_argument("--cols", type=int, required=True, help="grid cols (x_steps) the run was captured with")
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=800)
    args = ap.parse_args()

    run_dir = os.path.abspath(args.run_dir)
    shot_dirs = sorted(d for d in os.listdir(run_dir) if d.startswith("shot_"))
    shot_numbers = [int(d.split("_")[1]) for d in shot_dirs]
    first_shot, last_shot = min(shot_numbers), max(shot_numbers)

    meta_first = load_meta(run_dir, first_shot)
    fx, fy = FX, FY
    cx, cy = args.width / 2.0, args.height / 2.0

    # Frame 1 (shot_02's prev_*) reconstructed the same way as
    # offline_restitch_debug_run.py; frames 2..N use the already-built
    # last_cloud_unshifted.ply from each shot's dump.
    frame1_depth = np.load(os.path.join(run_dir, f"shot_{first_shot:02d}", "prev_depth_mm.npy"))
    frame1_pcd = depth_to_points_plain(frame1_depth, args.width, args.height, fx, fy, cx, cy)
    frame1_pose = tuple(meta_first["prev_pose"])

    clouds = [frame1_pcd]
    poses_mm = [frame1_pose]
    for shot_n in range(first_shot, last_shot + 1):
        meta = load_meta(run_dir, shot_n)
        pcd = o3d.io.read_point_cloud(os.path.join(run_dir, f"shot_{shot_n:02d}", "last_cloud_unshifted.ply"))
        clouds.append(pcd)
        poses_mm.append(tuple(meta["last_pose"]))

    n_expected = args.rows * args.cols
    print(f"Loaded {len(clouds)} clouds (expected {n_expected} for a {args.rows}x{args.cols} grid)")
    if len(clouds) != n_expected:
        raise SystemExit(f"Cloud count mismatch -- check --rows/--cols match how this run was captured")

    for i, pcd in enumerate(clouds):
        print(f"  cloud {i}: {len(pcd.points)} points, pose={poses_mm[i]}")

    merged = stitch_serpentine_grid(
        clouds, poses_mm, rows=args.rows, cols=args.cols,
        x_axis=meta_first["x_axis"], x_sign=meta_first["x_sign"],
        y_axis=meta_first["y_axis"], dist_axis=meta_first["dist_axis"], dist_sign=meta_first["dist_sign"],
    )

    out_path = os.path.join(run_dir, "OFFLINE_POSE_GRAPH_RESTITCHED.ply")
    o3d.io.write_point_cloud(out_path, merged)
    print(f"Total points: {len(merged.points)}")
    print(f"Saved pose-graph re-stitched result to {out_path}")


if __name__ == "__main__":
    main()
