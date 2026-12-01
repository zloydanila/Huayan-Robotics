"""Capture for a scan: fast frame grab on a still arm + max-quality processing in background
worker PROCESSES, so the arm drives to the next point while the previous frame is processed.

Moved here from experiments/wall_scan/run_wall_scan.py (2026-12-02) unchanged: the robot service
and the desktop scan program use the same pipeline.
"""
import os
import time

import cv2
import numpy as np
import open3d as o3d

from rawshan.hw.camera.ferret_camera import Intrinsics
from rawshan.hw.camera.frame_processing import process_capture, _reject_glitched_frames


CAPTURE_FRAMES = 15  # frames averaged per capture. Was 30 (1s); 15 raises per-pixel noise by ~sqrt(2) (~0.013 -> ~0.018mm, see PRECISION_FINDINGS) -- far below the mm-level the wall map works at
CAPTURE_FLUSH_S = 0.2  # frames discarded right before a capture: anything still queued from while the arm was moving. Was a 1s "warm-up" -- the projector stays on the whole scan, so it isn't warming up
PROCESS_WORKERS = max(2, min(6, (os.cpu_count() or 4) - 4))   # 12 cores -> 6 (2026-11-26: 2 -> 6 workers: 21 -> 13 s per 12 frames)


# --- Background processing (runs in a separate PROCESS) ----------------------
#
# process_capture() (IR-guided denoise ~1.8s + outlier removal ~0.3s) used to
# run inside the control loop, with the arm standing still waiting for it.
# Now the loop only GRABS the frames (~0.5s) and hands them to a worker
# process; the arm drives to the next point while the previous capture is
# processed. A process, not a thread: heavy numpy/Open3D work in a thread can
# still stall the control loop, and that loop must refresh the arm's SpeedL
# command well inside its 0.5s watchdog.

def _process_job(depth_avg, color_bgr, ir_avg, intr: dict, depth_trunc_m: float):
    """Worker-process body: the same max-quality pipeline as the live
    capture. Returns plain arrays (Open3D objects don't cross processes).
    The camera's fixed depth pattern (depth_pattern.npz, if calibrated) is
    subtracted first; the raw depth saved to debug_runs stays uncorrected."""
    from rawshan.hw.camera.depth_pattern import apply_pattern
    from rawshan.hw.camera.camera_color import fix_color
    pcd = process_capture(apply_pattern(depth_avg), fix_color(color_bgr), ir_avg, Intrinsics(**intr), depth_trunc_m=depth_trunc_m)
    pts = np.asarray(pcd.points, dtype=np.float32)
    cols = np.asarray(pcd.colors, dtype=np.float32) if pcd.has_colors() else None
    return pts, cols


def _warm_up_worker():
    cv2.setNumThreads(2)        # several workers in parallel: each one shouldn't grab every core for OpenCV
    return True


class LazyCloud:
    """A capture whose point cloud is still being computed in the worker
    pool. WallScanCheckpoint1 keeps it as is and calls .get() only when it
    stitches (see _stitch_all)."""

    def __init__(self, future):
        self._future = future
        self._pcd = None

    def get(self) -> o3d.geometry.PointCloud:
        if self._pcd is None:
            pts, cols = self._future.result()
            pcd = o3d.geometry.PointCloud()
            pcd.points = o3d.utility.Vector3dVector(pts.astype(np.float64))
            if cols is not None:
                pcd.colors = o3d.utility.Vector3dVector(cols.astype(np.float64))
            self._pcd = pcd
        return self._pcd


def grab_frames(cam, n_frames: int, flush_s: float):
    """Fast capture for a still arm: drop frames queued during the move,
    grab n_frames, reject glitched frames (decided on a 4x-subsampled stack
    -- same rule as single_shot_max_quality, ~20x cheaper), average depth
    per pixel ignoring invalid zeros, average IR, keep the last colour."""
    t_end = time.monotonic() + flush_s
    while time.monotonic() < t_end:
        cam.read(timeout_ms=200)
    h, w = cam.intrinsics.height, cam.intrinsics.width
    stack = np.zeros((n_frames, h, w), dtype=np.float32)
    ir_acc = np.zeros((h, w), dtype=np.float32)
    color = None
    got = 0
    while got < n_frames:
        f = cam.read(timeout_ms=500)
        if f is None:
            continue
        stack[got] = f.depth_mm
        ir_acc += f.ir_gray
        color = f.color_bgr
        got += 1
    keep = _reject_glitched_frames(stack[:, ::4, ::4])
    if keep.sum() == 0:
        keep[:] = True
    stack = stack[keep]
    valid = stack > 0
    cnt = valid.sum(axis=0)
    depth = np.zeros((h, w), dtype=np.float32)
    ok = cnt > 0
    depth[ok] = (np.where(valid, stack, 0.0).sum(axis=0)[ok] / cnt[ok]).astype(np.float32)
    ir = (ir_acc / got).astype(np.uint8)
    return depth, color, ir
