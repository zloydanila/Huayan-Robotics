"""Loading a saved scan back from disk: shot_NN/ (depth_mm.npy, color.png, ir.png, meta.json) ->
point cloud, with the same frame processing as the live scan.

Moved here from experiments/wall_scan/offline_restitch_grid.py (2026-12-02) unchanged: the wall
code (camera_axes) and the offline experiments share it.
"""
import json
import os

import cv2
import numpy as np
import open3d as o3d

from rawshan.hw.camera.ferret_camera import Intrinsics
from rawshan.hw.camera.frame_processing import process_capture


# This project's Ferret, as reported live (cam.intrinsics) -- used when a
# shot's meta.json predates saving intrinsics.
DEFAULT_INTRINSICS = Intrinsics(width=1280, height=800, fx=956.2943725585938, fy=956.2943725585938,
                                cx=635.4732666015625, cy=395.5650329589844)


def crop_center(depth: np.ndarray, fraction: float) -> np.ndarray:
    """Zeroes everything outside the central `fraction` of the frame (per
    axis). Frame edges measure worse than the centre on the Ferret (see
    tests/precision -- ROI results); with heavy overlap between grid frames
    the edges are redundant anyway."""
    if fraction >= 1.0:
        return depth
    h, w = depth.shape
    kh, kw = int(round(h * fraction)), int(round(w * fraction))
    y0, x0 = (h - kh) // 2, (w - kw) // 2
    out = np.zeros_like(depth)
    out[y0:y0 + kh, x0:x0 + kw] = depth[y0:y0 + kh, x0:x0 + kw]
    return out


def load_shot(shot_dir: str, planned_pose: tuple, crop: float = 1.0, fuse_crop: float = None,
              flatfield: np.ndarray = None):
    """Returns (registration cloud, fusion cloud or None, pose, pose_is_real, intrinsics)."""
    meta_path = os.path.join(shot_dir, "meta.json")
    meta = json.load(open(meta_path)) if os.path.exists(meta_path) else {}
    pose = tuple(meta["pose"]) if "pose" in meta else planned_pose
    intr = Intrinsics(**meta["intrinsics"]) if meta.get("intrinsics") else DEFAULT_INTRINSICS

    depth = np.load(os.path.join(shot_dir, "depth_mm.npy")).astype(np.float32)
    if flatfield is not None:
        depth = np.where(depth > 0, depth - flatfield, 0.0).astype(np.float32)
    color = cv2.imread(os.path.join(shot_dir, "color.png"), cv2.IMREAD_COLOR)
    ir_path = os.path.join(shot_dir, "ir.png")
    ir = cv2.imread(ir_path, cv2.IMREAD_GRAYSCALE) if os.path.exists(ir_path) else None
    reg = build_cloud(crop_center(depth, crop), color, ir, intr)
    fuse = build_cloud(crop_center(depth, fuse_crop), color, ir, intr) if fuse_crop is not None else None
    return reg, fuse, pose, "pose" in meta, intr


def build_cloud(depth, color, ir, intr):
    from rawshan.hw.camera.camera_color import fix_color
    color = fix_color(color)  # colour content onto the depth pixel grid (camera_color.py)
    if ir is not None and color is not None:
        pcd = process_capture(depth, color, ir, intr)
    else:
        o3d_intr = o3d.camera.PinholeCameraIntrinsic(intr.width, intr.height, intr.fx, intr.fy, intr.cx, intr.cy)
        if color is not None:
            rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(
                o3d.geometry.Image(np.ascontiguousarray(color[:, :, ::-1])), o3d.geometry.Image(depth),
                depth_scale=1000.0, depth_trunc=4.0, convert_rgb_to_intensity=False)
            pcd = o3d.geometry.PointCloud.create_from_rgbd_image(rgbd, o3d_intr)
        else:
            pcd = o3d.geometry.PointCloud.create_from_depth_image(o3d.geometry.Image(depth), o3d_intr,
                                                                  depth_scale=1000.0, depth_trunc=4.0)
        pcd, _ = pcd.remove_statistical_outlier(nb_neighbors=20, std_ratio=1.5)
    return pcd

