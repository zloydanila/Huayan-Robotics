"""Single-shot Ferret capture -> max-quality coloured point cloud, no odometry/TSDF.

Pipeline: average N depth+IR frames (camera static) -> IR-guided edge-aware
denoise (the IR dot-pattern frame shows sharper geometric edges than the
already-smoothed depth map, so it drives where NOT to blur) -> drop pixels
where the IR signal is too weak/saturated for the depth there to be trusted
-> grab one color frame -> back-project to XYZ+RGB via depth intrinsics ->
statistical outlier removal.

Usage (from experiments/ferret/single_shot, using the repo-root .venv):
    ../../../../.venv/Scripts/python.exe single_shot_max_quality.py
    ../../../../.venv/Scripts/python.exe single_shot_max_quality.py --frames 60 --voxel 0.0
    ../../../../.venv/Scripts/python.exe single_shot_max_quality.py --no-color
    ../../../../.venv/Scripts/python.exe single_shot_max_quality.py --no-ir-guide --no-ir-confidence
"""
import argparse
import os
import sys
import time

import numpy as np
import cv2
import open3d as o3d

from rawshan.hw.camera.intrinsics import Intrinsics


def _reject_glitched_frames(depth_stack: np.ndarray, max_bad_fraction: float = 0.15,
                             glitch_mm: float = 50.0) -> np.ndarray:
    """Flags whole frames as glitched and excludes them from averaging.

    Observed on live preview: depth occasionally flashes solid red (near-zero
    bogus distance) for a single frame, then recovers -- a transient sensor/
    USB sync glitch, not a real measurement. A plain running-mean average
    can't detect this (no way to compare a frame against "the rest" without
    first collecting them all), so this takes the whole (n_frames, h, w)
    stack, computes a per-pixel median across frames as a robust reference
    (median tolerates a few bad frames per pixel, unlike mean), and discards
    any frame where too large a fraction of its valid pixels disagree with
    that reference by more than glitch_mm.

    Returns a boolean mask of shape (n_frames,): True = keep this frame.
    """
    n_frames = depth_stack.shape[0]
    valid = depth_stack > 0
    median_ref = np.median(np.where(valid, depth_stack, np.nan), axis=0)

    keep = np.ones(n_frames, dtype=bool)
    for i in range(n_frames):
        frame_valid = valid[i]
        if not frame_valid.any():
            keep[i] = False
            continue
        diff = np.abs(depth_stack[i][frame_valid] - median_ref[frame_valid])
        bad_fraction = np.nanmean(diff > glitch_mm)
        if bad_fraction > max_bad_fraction:
            keep[i] = False
    return keep


def average_depth_frames(cam: "FerretCamera", n_frames: int, warmup_seconds: float = 8.0,
                          reject_glitches: bool = True):
    """Captures n_frames depth maps (camera assumed static) and averages them
    pixel-wise, ignoring invalid (0) pixels per-pixel rather than dragging the
    mean toward zero. Reduces the sensor's per-pixel temporal noise, which is
    the dominant error source for a static single-pose capture (SL Sensor's
    own precision test modelled exactly this: std dev across repeated static
    scans, not single-frame accuracy).

    Also averages the IR frame (same per-pixel temporal noise argument
    applies -- the scene and the projected dot pattern are static) and
    returns the color frame from the last capture in the series (color isn't
    averaged -- only depth/IR benefit from this, color noise isn't the
    bottleneck here and the scene is static anyway).

    If reject_glitches, whole frames hit by a transient sensor glitch (see
    _reject_glitched_frames()) are excluded before averaging instead of
    silently corrupting the mean on affected pixels.
    """
    print(f"Warming up ({warmup_seconds:.1f}s -- Ferret's IR projector needs time to reach full depth coverage)...")
    warmup_deadline = time.time() + warmup_seconds
    while time.time() < warmup_deadline:
        cam.read(timeout_ms=500)

    h, w = cam.intrinsics.height, cam.intrinsics.width
    depth_stack = np.zeros((n_frames, h, w), dtype=np.float64)
    ir_accum = np.zeros((h, w), dtype=np.float64)
    last_color_bgr = None

    print(f"Capturing {n_frames} frames for averaging...")
    captured = 0
    while captured < n_frames:
        frame = cam.read(timeout_ms=500)
        if frame is None:
            continue
        depth_stack[captured] = frame.depth_mm.astype(np.float64)
        ir_accum += frame.ir_gray.astype(np.float64)
        last_color_bgr = frame.color_bgr
        captured += 1
        if captured % 10 == 0:
            print(f"  {captured}/{n_frames}")

    if reject_glitches:
        keep = _reject_glitched_frames(depth_stack)
        n_rejected = (~keep).sum()
        if n_rejected > 0:
            print(f"Rejected {n_rejected}/{n_frames} glitched frame(s) before averaging.")
        depth_stack = depth_stack[keep]

    valid = depth_stack > 0
    valid_count = valid.sum(axis=0)
    accum = np.where(valid, depth_stack, 0).sum(axis=0)

    # float32, not uint16: depth may carry sub-mm precision if FerretCamera
    # was opened with a finer OB_PROP_DEPTH_PRECISION_LEVEL_INT than the
    # 1mm default (see ferret_camera.py's get_depth_scale() handling) --
    # rounding to uint16 here would silently throw that precision away.
    averaged = np.zeros((h, w), dtype=np.float32)
    has_valid = valid_count > 0
    averaged[has_valid] = (accum[has_valid] / valid_count[has_valid]).astype(np.float32)
    ir_averaged = (ir_accum / captured).astype(np.uint8)

    coverage = has_valid.sum() / has_valid.size * 100
    print(f"Averaging done. Pixel coverage with >=1 valid sample: {coverage:.1f}%")
    return averaged, last_color_bgr, ir_averaged


def denoise_depth(depth_mm: np.ndarray) -> np.ndarray:
    """Edge-preserving smoothing using depth itself as the range signal.
    Plain Gaussian blur would smear real depth discontinuities (e.g. the
    edge of the wall) into ramps; bilateral filtering only averages pixels
    that are both spatially close AND close in depth value, so it denoises
    flat regions while leaving edges sharp.

    cv2.bilateralFilter requires float32, and works on the raw mm scale here
    (sigmaColor in mm, sigmaSpace in pixels).
    """
    depth_f32 = depth_mm.astype(np.float32)
    filtered = cv2.bilateralFilter(depth_f32, d=9, sigmaColor=30.0, sigmaSpace=9.0)
    filtered[depth_mm == 0] = 0
    return filtered


def denoise_depth_ir_guided(depth_mm: np.ndarray, ir_gray: np.ndarray,
                             radius: int = 4, sigma_space: float = 4.5, sigma_ir: float = 15.0) -> np.ndarray:
    """Joint bilateral filter: smooths depth using the IR dot-pattern frame
    as the range (edge) signal instead of depth itself.

    Why: depth is already the output of Ferret's internal disparity-to-depth
    conversion, so its edges are somewhat softened before it ever reaches us
    -- a depth-vs-depth bilateral filter (denoise_depth() above) can struggle
    to tell "real but shallow depth gradient" from "noise" near a soft edge.
    The IR frame shows the actual dot pattern on the physical surface, which
    has a sharp brightness jump at a real geometric edge (e.g. object vs.
    background) independent of how depth was processed. Using IR intensity
    as the range signal lets the filter smooth flat regions aggressively
    while stopping exactly at edges IR can see clearly.

    Pure numpy/OpenCV implementation since this project's opencv-python build
    has no cv2.ximgproc (that's the opencv-contrib package, not installed
    here) -- cv2.ximgproc.jointBilateralFilter would otherwise be the direct
    one-line equivalent.
    """
    h, w = depth_mm.shape
    depth_f = depth_mm.astype(np.float64)
    ir_f = ir_gray.astype(np.float64)
    valid = depth_mm > 0

    # Spatial Gaussian weight is the same for every pixel (separable from the
    # per-pixel range term), so precompute it once as a (2r+1)x(2r+1) kernel.
    ys, xs = np.mgrid[-radius:radius + 1, -radius:radius + 1]
    spatial_weight = np.exp(-(xs**2 + ys**2) / (2 * sigma_space**2))

    out = np.zeros_like(depth_f)
    weight_sum = np.zeros_like(depth_f)

    padded_depth = np.pad(depth_f, radius, mode="edge")
    padded_ir = np.pad(ir_f, radius, mode="edge")
    padded_valid = np.pad(valid, radius, mode="constant", constant_values=False)

    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            shifted_depth = padded_depth[radius + dy:radius + dy + h, radius + dx:radius + dx + w]
            shifted_ir = padded_ir[radius + dy:radius + dy + h, radius + dx:radius + dx + w]
            shifted_valid = padded_valid[radius + dy:radius + dy + h, radius + dx:radius + dx + w]

            range_weight = np.exp(-((shifted_ir - ir_f) ** 2) / (2 * sigma_ir**2))
            w_total = spatial_weight[dy + radius, dx + radius] * range_weight * shifted_valid

            out += w_total * shifted_depth
            weight_sum += w_total

    filtered = np.zeros_like(depth_f)
    has_weight = weight_sum > 0
    filtered[has_weight] = out[has_weight] / weight_sum[has_weight]
    filtered[~valid] = 0
    return filtered.astype(np.float32)


def ir_confidence_mask(ir_gray: np.ndarray, min_intensity: int = 8, max_intensity: int = 250) -> np.ndarray:
    """Flags pixels where the IR signal is too weak (dot pattern barely
    visible -- surface too far/dark/absorptive, or in shadow of the
    projector) or saturated (specular reflection blowing out the sensor) for
    the depth value there to be trusted, even if depth itself isn't zero.
    Ferret's internal disparity matching can still produce a depth value in
    these regions that looks superficially valid but is actually noisy or
    wrong, since IR confidence and depth validity aren't the same thing.
    """
    return (ir_gray >= min_intensity) & (ir_gray <= max_intensity)


def depth_to_points(depth_mm: np.ndarray, intr: Intrinsics, depth_trunc_m: float = 4.0,
                     color_bgr: np.ndarray = None) -> o3d.geometry.PointCloud:
    """Back-projects a depth map (optionally + a colour frame) to a point
    cloud using the pinhole model (eq. 6 in the SL Sensor paper, solved for a
    single known camera rather than a camera+projector pair since Ferret's
    SDK already gives metric depth directly).

    Depth and color are requested at the same resolution by FerretCamera (see
    its read() docstring -- no AlignFilter on this device), so they already
    line up pixel-for-pixel; no extra warp needed here.
    """
    o3d_intr = o3d.camera.PinholeCameraIntrinsic(
        intr.width, intr.height, intr.fx, intr.fy, intr.cx, intr.cy
    )
    if color_bgr is None:
        depth_image = o3d.geometry.Image(depth_mm)
        return o3d.geometry.PointCloud.create_from_depth_image(
            depth_image, o3d_intr, depth_scale=1000.0, depth_trunc=depth_trunc_m
        )

    color_rgb = np.ascontiguousarray(color_bgr[:, :, ::-1])
    rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(
        o3d.geometry.Image(color_rgb), o3d.geometry.Image(depth_mm),
        depth_scale=1000.0, depth_trunc=depth_trunc_m, convert_rgb_to_intensity=False,
    )
    return o3d.geometry.PointCloud.create_from_rgbd_image(rgbd, o3d_intr)


def process_capture(depth_avg: np.ndarray, color_bgr: np.ndarray, ir_avg: np.ndarray, intr: Intrinsics, *,
                     use_ir_guide: bool = True, use_ir_confidence: bool = True, use_color: bool = True,
                     depth_trunc_m: float = 4.0, voxel: float = 0.0,
                     nb_neighbors: int = 20, std_ratio: float = 1.5) -> o3d.geometry.PointCloud:
    """Shared post-processing pipeline (denoise -> confidence mask -> back-
    project -> downsample -> outlier removal) used by both the CLI entry
    point below and capture_ui.py, so the two stay in sync.
    """
    depth_clean = denoise_depth_ir_guided(depth_avg, ir_avg) if use_ir_guide else denoise_depth(depth_avg)

    if use_ir_confidence:
        confident = ir_confidence_mask(ir_avg)
        depth_clean = depth_clean.copy()
        depth_clean[~confident] = 0

    pcd = depth_to_points(depth_clean, intr, depth_trunc_m, color_bgr=color_bgr if use_color else None)
    print(f"Points after back-projection: {len(pcd.points)}")

    if voxel > 0:
        pcd = pcd.voxel_down_sample(voxel)
        print(f"Points after voxel downsample ({voxel} m): {len(pcd.points)}")

    pcd, _ = pcd.remove_statistical_outlier(nb_neighbors=nb_neighbors, std_ratio=std_ratio)
    print(f"Points after statistical outlier removal: {len(pcd.points)}")

    if not use_color:
        pcd.paint_uniform_color([0.6, 0.6, 0.6])
    return pcd


def colorize_depth(depth_mm: np.ndarray, max_mm: int = 5000) -> np.ndarray:
    """Depth (mm) -> JET colour picture for display, invalid pixels black."""
    depth_clipped = np.clip(depth_mm, 0, max_mm)
    depth_norm = cv2.normalize(depth_clipped, None, 0, 255, cv2.NORM_MINMAX, dtype=cv2.CV_8U)
    img = cv2.applyColorMap(depth_norm, cv2.COLORMAP_JET)
    img[depth_mm == 0] = [0, 0, 0]
    return img


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frames", type=int, default=30, help="Depth frames to average (camera must stay still)")
    parser.add_argument("--warmup-seconds", type=float, default=8.0,
                         help="Seconds to discard before averaging -- Ferret's structured-light "
                              "projector takes ~5-8s to warm up to full depth coverage after stream start")
    parser.add_argument("--voxel", type=float, default=0.0, help="Voxel downsample size in metres; 0 disables it")
    parser.add_argument("--nb-neighbors", type=int, default=20, help="Statistical outlier removal: neighbour count")
    parser.add_argument("--std-ratio", type=float, default=1.5, help="Statistical outlier removal: std-dev threshold")
    parser.add_argument("--depth-trunc", type=float, default=4.0, help="Max depth in metres kept in the cloud")
    parser.add_argument("--save", type=str, default=None, help="Optional output .ply path")
    parser.add_argument("--no-view", action="store_true", help="Skip opening the Open3D viewer")
    parser.add_argument("--no-color", action="store_true", help="Output a flat grey cloud instead of coloured")
    parser.add_argument("--no-ir-guide", action="store_true", help="Use plain depth-vs-depth bilateral instead of IR-guided")
    parser.add_argument("--no-ir-confidence", action="store_true", help="Don't drop pixels with weak/saturated IR")
    args = parser.parse_args()

    from pyorbbecsdk import OBDepthPrecisionLevel
    from rawshan.hw.camera.ferret_camera import FerretCamera
    with FerretCamera(depth_precision=OBDepthPrecisionLevel.ZERO_POINT_ZERO_FIVE_MM) as cam:
        print(f"Connected: {cam.device_name()}")
        print(f"Intrinsics: {cam.intrinsics}")

        depth_avg, color_bgr, ir_avg = average_depth_frames(cam, args.frames, args.warmup_seconds)
        intr = cam.intrinsics

    pcd = process_capture(
        depth_avg, color_bgr, ir_avg, intr,
        use_ir_guide=not args.no_ir_guide,
        use_ir_confidence=not args.no_ir_confidence,
        use_color=(not args.no_color) and color_bgr is not None,
        depth_trunc_m=args.depth_trunc, voxel=args.voxel,
        nb_neighbors=args.nb_neighbors, std_ratio=args.std_ratio,
    )

    if args.save:
        o3d.io.write_point_cloud(args.save, pcd)
        print(f"Saved to {args.save}")

    if not args.no_view:
        o3d.visualization.draw_geometries(
            [pcd],
            window_name="Ferret single-shot point cloud (max quality)",
            width=1280, height=800,
        )


if __name__ == "__main__":
    main()
