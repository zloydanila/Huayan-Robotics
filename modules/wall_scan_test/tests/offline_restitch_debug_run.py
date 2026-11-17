"""Offline replay of a grid stitch using REAL captured depth data from a
debug_runs/<timestamp>/ directory -- no robot/camera needed. Lets us iterate
on the stitching algorithm (ICP params, translation-only vs full 6-DOF,
overlap fraction, etc.) against real captured data instead of re-scanning
every time. Point this at any past debug_dir produced by
WallScanCheckpoint1(debug_dir=...) (see standoff_calibrate_ui.py's 'T'
handler) to re-test current code against it.

Frame 1 has no saved .ply (only shot_02 onward are dumped, since shot 1 is
never stitched against anything) -- reconstructed from shot_02's
prev_depth_mm.npy via a plain pinhole back-projection (no IR-guided denoise,
since IR wasn't saved either -- fine for testing the STITCHING algorithm,
which doesn't care about per-point denoise quality). Later frames use the
already-built last_cloud_unshifted.ply from each shot's debug dump directly.

Usage:
    ../../../.venv/Scripts/python.exe offline_restitch_debug_run.py debug_runs/20261102_222608
"""
import sys
import os
import json
import argparse
import numpy as np
import open3d as o3d

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from wall_scan_checkpoint1 import WallScanCheckpoint1  # noqa: E402


def depth_to_points_plain(depth_mm, width, height, fx, fy, cx, cy, depth_trunc_m=4.0):
    o3d_intr = o3d.camera.PinholeCameraIntrinsic(width, height, fx, fy, cx, cy)
    depth_image = o3d.geometry.Image(depth_mm.astype(np.float32))
    return o3d.geometry.PointCloud.create_from_depth_image(
        depth_image, o3d_intr, depth_scale=1000.0, depth_trunc=depth_trunc_m)


# This project's one Ferret camera's real fx/fy, as fixed physical
# properties of the lens -- doesn't change between runs. Derived once from
# the 20261102_222608 run's logged step_mm/y_step_mm (which WAS computed
# from the camera's real intrinsics via compute_overlap_step_mm/_y_mm) at
# its known OVERLAP_FRACTION=0.65 and this project's standard 260mm
# standoff: frame_width_mm = step_mm/(1-0.65); fx = 260*1280/frame_width_mm.
# NOT re-derived per run from each run's own step_mm, because step_mm
# encodes OVERLAP_FRACTION at RUN TIME, which has changed between runs
# (0.5 -> 0.65) -- using the run's own step_mm without knowing which
# overlap fraction was active when it was captured silently gives a wrong
# fx. The lens itself didn't change, so a fixed constant is both simpler
# and more correct than re-deriving per run.
FX = FY = 956.2943725585938


def intrinsics_for(width, height):
    return FX, FY, width / 2.0, height / 2.0


def load_meta(run_dir, shot_n):
    with open(os.path.join(run_dir, f"shot_{shot_n:02d}", "meta.json")) as f:
        return json.load(f)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir", help="path to a debug_runs/<timestamp> directory (relative or absolute)")
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=800)
    args = ap.parse_args()

    run_dir = os.path.abspath(args.run_dir)
    shot_dirs = sorted(d for d in os.listdir(run_dir) if d.startswith("shot_"))
    if not shot_dirs:
        raise SystemExit(f"No shot_NN/ directories found under {run_dir}")
    shot_numbers = [int(d.split("_")[1]) for d in shot_dirs]
    first_shot, last_shot = min(shot_numbers), max(shot_numbers)

    meta_first = load_meta(run_dir, first_shot)
    fx, fy, cx, cy = intrinsics_for(args.width, args.height)
    print(f"Using intrinsics: fx={fx:.2f} fy={fy:.2f} cx={cx:.1f} cy={cy:.1f}")

    frame1_depth = np.load(os.path.join(run_dir, f"shot_{first_shot:02d}", "prev_depth_mm.npy"))
    frame1_pcd = depth_to_points_plain(frame1_depth, args.width, args.height, fx, fy, cx, cy)
    frame1_pose = tuple(meta_first["prev_pose"])
    print(f"Frame 1: {len(frame1_pcd.points)} points, pose={frame1_pose}")

    cp = WallScanCheckpoint1(
        x_axis=meta_first["x_axis"], x_sign=meta_first["x_sign"], step_mm=meta_first["step_mm"],
        y_axis=meta_first["y_axis"], y_sign=meta_first["y_sign"], y_step_mm=meta_first["y_step_mm"],
        dist_axis=meta_first["dist_axis"], dist_sign=meta_first["dist_sign"],
        x_steps=meta_first.get("col", 0) + 1, y_steps=meta_first.get("row", 0) + 1,  # placeholder, not used by _stitch()
    )
    cp.result = frame1_pcd
    cp._prev_pcd = frame1_pcd
    cp._prev_pose = frame1_pose
    cp._prev_raw = None
    cp._shot_index = first_shot - 1

    prev_row = 0  # frame 1 is always row 0
    for shot_n in range(first_shot, last_shot + 1):
        meta = load_meta(run_dir, shot_n)
        last_pcd = o3d.io.read_point_cloud(os.path.join(run_dir, f"shot_{shot_n:02d}", "last_cloud_unshifted.ply"))
        cp._last_pcd = last_pcd
        cp._last_pose = tuple(meta["last_pose"])
        cp._last_raw = None
        # _move_axis only affects the X-only overlap diagnostic, skipped
        # anyway when _prev_raw/_last_raw are None -- set correctly
        # regardless, from this shot's own row vs the previous shot's row.
        cp._move_axis = cp.y_axis if meta["row"] != prev_row else cp.x_axis
        prev_row = meta["row"]
        cp._shot_index = shot_n

        cp._stitch()
        print(f"Shot {shot_n}: fitness={cp._icp_fitness:.3f} rmse={cp._icp_rmse:.4f}m "
              f"total_points={len(cp.result.points)}")

        # Mirror _advance_to_next_shot()'s bookkeeping: the NEXT stitch
        # registers against THIS shot's capture, not the original frame 1.
        cp._prev_pcd = cp._last_pcd
        cp._prev_pose = cp._last_pose
        cp._prev_raw = cp._last_raw

    out_path = os.path.join(run_dir, "OFFLINE_RESTITCHED.ply")
    o3d.io.write_point_cloud(out_path, cp.result)
    print(f"Saved offline re-stitched result to {out_path}")


if __name__ == "__main__":
    main()
