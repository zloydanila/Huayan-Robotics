"""Ferret capture UI: live color/depth/IR preview + a "Capture" button that
runs the same max-quality pipeline as single_shot_max_quality.py (frame
averaging + bilateral denoise + outlier removal), then opens the result in
Open3D in one of three view modes.

Controls:
    SPACE / c  - capture (normal: averages CAPTURE_FRAMES depth frames)
    u          - ultra capture (averages ULTRA_FRAMES depth frames -- more
                 averaging means more temporal-noise cancellation, at the
                 cost of needing the camera to stay still longer; see
                 average_depth_frames()'s docstring in single_shot_max_quality.py)
    1          - after a capture: view as monochrome points (geometry only)
    2          - after a capture: view as colour points (RGB from camera)
    3          - after a capture: view as height map (colour-mapped by Z)
    q / ESC    - quit

Usage (from modules/ferret/tests/single_shot, using the repo-root .venv):
    ../../../../.venv/Scripts/python.exe capture_ui.py
"""
import os
import sys
import time

import numpy as np
import cv2
import open3d as o3d

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))  # modules/ferret/ for ferret_camera.py

from pyorbbecsdk import OBDepthPrecisionLevel
from ferret_camera import FerretCamera
from single_shot_max_quality import average_depth_frames, process_capture

TILE_W, TILE_H = 480, 300
WARMUP_SECONDS = 8.0
CAPTURE_FRAMES = 30
ULTRA_FRAMES = 150  # ~5s at 30fps; camera must stay fully still for the whole capture


def colorize_depth(depth_mm: np.ndarray, max_mm: int = 5000) -> np.ndarray:
    depth_clipped = np.clip(depth_mm, 0, max_mm)
    depth_norm = cv2.normalize(depth_clipped, None, 0, 255, cv2.NORM_MINMAX, dtype=cv2.CV_8U)
    img = cv2.applyColorMap(depth_norm, cv2.COLORMAP_JET)
    img[depth_mm == 0] = [0, 0, 0]
    return img


def make_panel(img_bgr: np.ndarray, label: str) -> np.ndarray:
    panel = cv2.resize(img_bgr, (TILE_W, TILE_H))
    cv2.putText(panel, label, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    return panel


def height_colored_cloud(pcd: o3d.geometry.PointCloud) -> o3d.geometry.PointCloud:
    """Recolours a point cloud by its Z (height/depth) value, independent of
    whatever colour (if any) it already carries. Reuses cv2.applyColorMap
    (TURBO -- smoother perceptual gradient than JET) rather than pulling in
    matplotlib just for this one colormap lookup.
    """
    points = np.asarray(pcd.points)
    out = o3d.geometry.PointCloud(pcd)
    if len(points) == 0:
        return out
    z = points[:, 2]
    z_min, z_max = z.min(), z.max()
    z_norm = (z - z_min) / (z_max - z_min) if z_max > z_min else np.zeros_like(z)
    z_u8 = (z_norm * 255).astype(np.uint8).reshape(-1, 1)
    colormap = cv2.COLORMAP_TURBO if hasattr(cv2, "COLORMAP_TURBO") else cv2.COLORMAP_JET
    bgr = cv2.applyColorMap(z_u8, colormap).reshape(-1, 3)
    rgb = bgr[:, ::-1].astype(np.float64) / 255.0
    out.colors = o3d.utility.Vector3dVector(rgb)
    return out


def run_capture(cam: FerretCamera, n_frames: int = CAPTURE_FRAMES, depth_trunc_m: float = 4.0):
    """Runs the max-quality pipeline (shorter warmup here -- the projector
    already warmed up once at startup, this just re-settles after whatever
    camera motion happened since) and returns a coloured point cloud.
    """
    print(f"\n--- Capturing ({n_frames} frames) ---")
    depth_avg, color_bgr, ir_avg = average_depth_frames(cam, n_frames, warmup_seconds=1.0)
    pcd = process_capture(depth_avg, color_bgr, ir_avg, cam.intrinsics, depth_trunc_m=depth_trunc_m)
    print(f"Capture done: {len(pcd.points)} points.")
    return pcd


def show_cloud(pcd: o3d.geometry.PointCloud, mode: str):
    view = o3d.geometry.PointCloud(pcd)
    if mode == "mono":
        view.paint_uniform_color([0.6, 0.6, 0.6])
        title = "Capture - monochrome points"
    elif mode == "color":
        if not view.has_colors():
            view.paint_uniform_color([0.6, 0.6, 0.6])
        title = "Capture - colour points"
    elif mode == "height":
        view = height_colored_cloud(view)
        title = "Capture - height map (Z colour-coded)"
    else:
        raise ValueError(mode)
    o3d.visualization.draw_geometries([view], window_name=title, width=1280, height=800)


def main():
    with FerretCamera(depth_precision=OBDepthPrecisionLevel.ZERO_POINT_ZERO_FIVE_MM) as cam:
        print(f"Connected: {cam.device_name()}")
        print(f"Intrinsics: {cam.intrinsics}")
        print(f"Warming up projector ({WARMUP_SECONDS:.0f}s)...")
        deadline = time.time() + WARMUP_SECONDS
        while time.time() < deadline:
            cam.read(timeout_ms=500)

        print("Ready. SPACE/c=capture, u=ultra capture, 1/2/3=view last capture (mono/color/height), q=quit.")

        last_pcd = None
        status = "No capture yet. Press SPACE to capture."

        while True:
            frame = cam.read(timeout_ms=200)
            if frame is None:
                continue

            color_panel = make_panel(frame.color_bgr, "Color")
            depth_panel = make_panel(colorize_depth(frame.depth_mm), "Depth (colour-mapped)")
            ir_bgr = cv2.cvtColor(frame.ir_gray, cv2.COLOR_GRAY2BGR)
            ir_panel = make_panel(ir_bgr, "IR")

            status_panel = np.zeros((TILE_H, TILE_W, 3), dtype=np.uint8)
            cv2.putText(status_panel, "Ferret Capture", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            cv2.putText(status_panel, status, (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 200), 1)
            cv2.putText(status_panel, f"[SPACE/c] capture ({CAPTURE_FRAMES}f)", (10, 140),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)
            cv2.putText(status_panel, f"[u] ultra capture ({ULTRA_FRAMES}f, hold still ~{ULTRA_FRAMES/30:.0f}s)",
                        (10, 165), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)
            cv2.putText(status_panel, "[1] mono  [2] color  [3] height", (10, 190),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)
            cv2.putText(status_panel, "[q] quit", (10, 215), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)

            top = np.hstack([color_panel, depth_panel])
            bottom = np.hstack([ir_panel, status_panel])
            canvas = np.vstack([top, bottom])

            cv2.imshow("Ferret Capture UI", canvas)
            key = cv2.waitKey(1) & 0xFF

            if key == ord('q') or key == 27:
                break
            elif key == ord(' ') or key == ord('c'):
                status = "Capturing..."
                cv2.imshow("Ferret Capture UI", canvas)
                cv2.waitKey(1)
                last_pcd = run_capture(cam, n_frames=CAPTURE_FRAMES)
                status = f"Captured {len(last_pcd.points)} points. Press 1/2/3 to view."
            elif key == ord('u'):
                status = f"Ultra capturing ({ULTRA_FRAMES} frames, hold still)..."
                cv2.imshow("Ferret Capture UI", canvas)
                cv2.waitKey(1)
                last_pcd = run_capture(cam, n_frames=ULTRA_FRAMES)
                status = f"Ultra capture: {len(last_pcd.points)} points. Press 1/2/3 to view."
            elif key in (ord('1'), ord('2'), ord('3')) and last_pcd is not None:
                mode = {ord('1'): "mono", ord('2'): "color", ord('3'): "height"}[key]
                show_cloud(last_pcd, mode)
            elif key in (ord('1'), ord('2'), ord('3')) and last_pcd is None:
                status = "No capture yet. Press SPACE first."

    cv2.destroyAllWindows()
    print("Done.")


if __name__ == "__main__":
    main()
