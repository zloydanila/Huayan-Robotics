"""Offline re-stitch of a grid scan saved by run_wall_scan.py (or Shift+T in
standoff_calibrate_ui.py): debug_runs/<timestamp>/ with shot_NN/ folders and
scan_plan.json. No robot or camera needed -- lets the stitching be changed
and re-checked against real captured data.

Per shot it uses:
  - depth_mm.npy (+ color.png, + ir.png if present -> the same
    process_capture() pipeline as the live scan; without ir.png a plain
    back-projection is used, no IR-confidence mask)
  - the ACTUAL TCP pose from shot_NN/meta.json; runs captured before poses
    were saved fall back to the PLANNED grid point from scan_plan.json
    (within the 2mm move tolerance plus whatever distance hold did between
    rows -- fine for checking the layout, not for final accuracy)

Prints the stitched size next to the size the robot poses imply -- the
check that caught a stitch collapsing a ~900mm scan to ~390mm.

Usage (from the repo root):
    .\\.venv\\Scripts\\python.exe modules\\wall_scan_test\\tests\\offline_restitch_grid.py modules\\wall_scan_test\\tests\\debug_runs\\20261113_052408
    ... --no-view   (just numbers + saved .ply)
"""
import argparse
import json
import os
import sys

import numpy as np
import cv2
import open3d as o3d

_HERE = os.path.dirname(os.path.abspath(__file__))
_WALL_SCAN_DIR = os.path.dirname(_HERE)
_MODULES_DIR = os.path.dirname(_WALL_SCAN_DIR)
for _p in (_WALL_SCAN_DIR, os.path.join(_MODULES_DIR, "ferret"), os.path.join(_MODULES_DIR, "ferret", "tests", "single_shot")):
    sys.path.insert(0, _p)

from pose_graph_stitch import stitch_serpentine_grid_parallel  # noqa: E402
from scan_region import GridPlan  # noqa: E402
from wall_heightmap import compute_wall_heightmap, show_heightmap  # noqa: E402
from ferret_camera import Intrinsics  # noqa: E402
from single_shot_max_quality import process_capture  # noqa: E402

# This project's Ferret, as reported live (cam.intrinsics) -- used when a
# shot's meta.json predates saving intrinsics.
DEFAULT_INTRINSICS = Intrinsics(width=1280, height=800, fx=956.2943725585938, fy=956.2943725585938,
                                cx=635.4732666015625, cy=395.5650329589844)


def plane_extents_mm(pcd: o3d.geometry.PointCloud) -> tuple:
    pts = np.asarray(pcd.voxel_down_sample(0.003).points)
    c = pts.mean(axis=0)
    _, _, vt = np.linalg.svd(pts - c, full_matrices=False)
    proj = (pts - c) @ vt.T
    lo, hi = np.percentile(proj[:, :2], [0.5, 99.5], axis=0)
    return tuple(1000.0 * (hi - lo))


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


def seam_metrics(heightmap_mm: np.ndarray, cell_mm: float = 2.0, smooth_mm: float = 30.0) -> dict:
    """Numbers for "how stripy is it": real wall/plywood shape is smooth over
    tens of mm, frame-to-frame seams are sharp steps. roughness = std of the
    heightmap minus its own ~smooth_mm-smoothed version (NaN-aware), step95 =
    95th percentile of |height difference| between horizontally adjacent
    cells."""
    import cv2 as _cv2
    h = heightmap_mm.astype(np.float64)
    valid = np.isfinite(h)
    filled = np.where(valid, h, 0.0)
    sigma = smooth_mm / cell_mm
    num = _cv2.GaussianBlur(filled, (0, 0), sigma)
    den = _cv2.GaussianBlur(valid.astype(np.float64), (0, 0), sigma)
    smooth = np.where(den > 0.2, num / np.maximum(den, 1e-9), np.nan)
    resid = h - smooth
    resid = resid[np.isfinite(resid)]
    dx = np.abs(np.diff(h, axis=1))
    dx = dx[np.isfinite(dx)]
    return dict(roughness_mm=float(np.std(resid)), step95_mm=float(np.percentile(dx, 95)))


def estimate_flatfield(depth_frames: list, intr: Intrinsics) -> np.ndarray:
    """Systematic per-pixel depth bias of the sensor (mm, H x W), from frames
    of a roughly flat surface taken at DIFFERENT places: fit a plane to each
    frame, pool the residuals by pixel position, fit a smooth 2nd-order
    surface in (u, v). Local warps of the surface average out across
    frames; the sensor's own bowl/saddle -- identical in every frame --
    stays. Positive = the sensor reads that pixel too far."""
    h, w = depth_frames[0].shape
    us, vs, rs = [], [], []
    rng = np.random.default_rng(0)
    for z in depth_frames:
        v, u = np.nonzero(z > 0)
        if v.size < 20000:
            continue
        pick = rng.choice(v.size, size=min(v.size, 40000), replace=False)
        v, u = v[pick], u[pick]
        zz = z[v, u].astype(np.float64)
        X = (u - intr.cx) * zz / intr.fx
        Y = (v - intr.cy) * zz / intr.fy
        keep = np.ones(zz.size, bool)
        for _ in range(3):
            A = np.c_[X[keep], Y[keep], np.ones(keep.sum())]
            coef, *_ = np.linalg.lstsq(A, zz[keep], rcond=None)
            r = zz - (coef[0] * X + coef[1] * Y + coef[2])
            keep = np.abs(r) < 3.0
        us.append(u[keep]); vs.append(v[keep]); rs.append(r[keep])
    u = np.concatenate(us) / w - 0.5
    v = np.concatenate(vs) / h - 0.5
    r = np.concatenate(rs)
    A = np.c_[np.ones_like(u), u, v, u * u, u * v, v * v]
    coef, *_ = np.linalg.lstsq(A, r, rcond=None)
    gv, gu = np.mgrid[0:h, 0:w]
    gu, gv = gu / w - 0.5, gv / h - 0.5
    return (coef[0] + coef[1] * gu + coef[2] * gv + coef[3] * gu * gu + coef[4] * gu * gv + coef[5] * gv * gv
            ).astype(np.float32)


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
    from camera_color import fix_color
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


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("run_dir")
    ap.add_argument("--out", default="OFFLINE_RESTITCHED.ply", help="file name inside run_dir")
    ap.add_argument("--workers", type=int, default=4, help="parallel registration processes (memory!)")
    ap.add_argument("--crop", type=float, default=1.0,
                    help="центральная доля кадра для СОВМЕЩЕНИЯ (по каждой оси), 1.0 = весь кадр")
    ap.add_argument("--fuse-crop", type=float, default=None,
                    help="центральная доля кадра для ИТОГОВОГО облака/карты (по умолчанию = как --crop)")
    ap.add_argument("--png", default=None, help="сохранить карту высот картинкой (имя файла в run_dir)")
    ap.add_argument("--flatfield", choices=["none", "odd", "all"], default="none",
                    help="вычесть систематический перекос глубины камеры, оценённый по нечётным кадрам (odd) "
                         "или по всем (all) этого же прогона")
    ap.add_argument("--no-pattern", action="store_true", help="не вычитать волну камеры (depth_pattern.npz)")
    ap.add_argument("--no-seam-adjust", action="store_true", help="не выравнивать кадры по перекрытиям (seam_adjust)")
    ap.add_argument("--no-feather", action="store_true", help="карта как раньше: медиана, без плавного смешивания у краёв кадров")
    ap.add_argument("--no-view", action="store_true")
    ap.add_argument("--no-handeye", action="store_true",
                    help="раскладывать кадры по старой формуле осей, без калибровки камеры на руке")
    args = ap.parse_args()

    run_dir = os.path.abspath(args.run_dir)
    data = json.load(open(os.path.join(run_dir, "scan_plan.json"), encoding="utf-8"))
    p, dist = data["plan"], data["calibration"]["distance"]
    plan = GridPlan(**{k: p[k] for k in ("x_axis", "y_axis", "x_sign", "y_sign", "cols", "rows", "step_x_mm",
                                         "step_y_mm", "span_x_mm", "span_y_mm")}, start_pose=tuple(p["start_pose"]))
    planned = plan.waypoints()

    clouds, fuse_clouds, poses, real_poses = [], [], [], 0
    intr = DEFAULT_INTRINSICS
    flatfield = None
    if args.flatfield != "none":
        idx = range(0, plan.frames, 2) if args.flatfield == "odd" else range(plan.frames)  # shot_01, 03, ... = index 0, 2, ...
        frames = [np.load(os.path.join(run_dir, f"shot_{i + 1:02d}", "depth_mm.npy")).astype(np.float32) for i in idx]
        flatfield = estimate_flatfield(frames, DEFAULT_INTRINSICS)
        np.save(os.path.join(run_dir, "flatfield.npy"), flatfield)
        print(f"Перекос камеры (по {len(frames)} кадрам): от {flatfield.min():+.2f} до {flatfield.max():+.2f} мм, "
              f"сохранён в flatfield.npy")
    elif not args.no_pattern:
        from depth_pattern import load_pattern_image
        flatfield = load_pattern_image()  # same correction the live scan applies (None if not calibrated)
        print("Волна камеры: " + ("вычитается (depth_pattern.npz)" if flatfield is not None else "файла калибровки нет"))
    for i in range(plan.frames):
        shot_dir = os.path.join(run_dir, f"shot_{i + 1:02d}")
        if not os.path.isdir(shot_dir):
            raise SystemExit(f"Нет {shot_dir} -- скан неполный ({i} из {plan.frames} кадров).")
        pcd, fuse, pose, is_real, intr = load_shot(shot_dir, planned[i], args.crop, args.fuse_crop, flatfield)
        clouds.append(pcd)
        if fuse is not None:
            fuse_clouds.append(fuse)
        poses.append(pose)
        real_poses += int(is_real)
    print(f"Загружено {len(clouds)} кадров, сетка {plan.cols}x{plan.rows}; "
          f"позы: {real_poses} настоящих, {len(clouds) - real_poses} из плана")

    weights = None
    cam_R = None
    if not args.no_handeye:
        sys.path.insert(0, os.path.join(_MODULES_DIR, "hand_eye"))
        import to_base
        cam_R = to_base.stitch_rotation(poses[0])
    print("Раскладка кадров: " + ("по калибровке камеры на руке (hand-eye)" if cam_R is not None else "по формуле осей"))
    merged, abs_poses = stitch_serpentine_grid_parallel(
        clouds, poses, rows=plan.rows, cols=plan.cols, x_axis=plan.x_axis, x_sign=plan.x_sign,
        y_axis=plan.y_axis, dist_axis=dist["axis"], dist_sign=dist["sign"], max_workers=args.workers,
        merge_clouds=fuse_clouds if args.fuse_crop is not None else None, return_poses=True, cam_R=cam_R)
    if not args.no_seam_adjust:
        from seam_adjust import adjust_and_merge
        merged, info = adjust_and_merge(fuse_clouds if args.fuse_crop is not None else clouds, abs_poses, intr,
                                        return_info=True)
        weights = None if args.no_feather else info["weights"]
        print(f"Выравнивание кадров: расхождение в перекрытиях {info['before_rms_mm']:.3f} -> {info['after_rms_mm']:.3f} мм")

    depth_mm = float(np.median([np.median(np.asarray(c.points)[:, 2]) for c in clouds if len(c.points)])) * 1000.0
    frame_w, frame_h = depth_mm * intr.width / intr.fx, depth_mm * intr.height / intr.fy
    got = plane_extents_mm(merged)
    print(f"\nСшито: {len(merged.points)} точек")
    print(f"Размер по сшивке:      {got[0]:.0f} x {got[1]:.0f} мм")
    print(f"Размер по позам руки:  до ~{plan.span_x_mm + frame_w:.0f} x {plan.span_y_mm + frame_h:.0f} мм "
          f"(центры кадров {plan.span_x_mm:.0f} x {plan.span_y_mm:.0f} + кадр {frame_w:.0f} x {frame_h:.0f}; "
          f"меньше, если стена не заполняет кадры)")

    out = os.path.join(run_dir, args.out)
    o3d.io.write_point_cloud(out, merged)
    print(f"Сохранено: {out}")

    hm = compute_wall_heightmap(merged, weights=weights)
    if weights is not None:
        np.save(os.path.join(run_dir, os.path.splitext(args.out)[0] + "_weights.npy"), weights.astype(np.float16))
    s = hm["stats"]
    print(f"Карта высот: std={s['std_mm']:.2f} мм, 5-95% = {s['p05_mm']:+.1f}..{s['p95_mm']:+.1f} мм, "
          f"min/max = {s['min_mm']:+.1f}/{s['max_mm']:+.1f} мм")
    m = seam_metrics(hm["heightmap_mm"])
    label = (f"crop={args.crop}" + (f" fuse={args.fuse_crop}" if args.fuse_crop is not None else "")
             + (f" flatfield={args.flatfield}" if args.flatfield != "none" else ""))
    print(f"Полосы/швы ({label}): мелкая шероховатость {m['roughness_mm']:.3f} мм, "
          f"скачок между соседними клетками (95%) {m['step95_mm']:.3f} мм")
    if args.png:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(10, 4.5))
        im = ax.imshow(hm["heightmap_mm"], extent=hm["extent_mm"], origin="lower", cmap="RdBu_r",
                       vmin=-2.2, vmax=2.2, interpolation="nearest")
        ax.set_title(f"{label}  std={s['std_mm']:.2f}  roughness={m['roughness_mm']:.3f}  step95={m['step95_mm']:.3f} mm")
        ax.set_xlabel("Along wall (mm)"); ax.set_ylabel("Up wall (mm)")
        fig.colorbar(im, ax=ax, label="mm")
        fig.tight_layout(); fig.savefig(os.path.join(run_dir, args.png), dpi=90); plt.close(fig)
    if not args.no_view:
        show_heightmap(hm, title="Offline re-stitch heightmap")


if __name__ == "__main__":
    main()
