"""Files of an object scan: data/objects/<YYYYmmdd_HHMMSS>/
    shot_NN/        depth_mm.npy, color.png, ir.png, meta.json (flange pose, T_base_depth, intrinsics) -- raw
    model.ply       the object, merged, robot base, METRES (the result)
    mesh.ply / .bin the object as a triangle mesh (mesh.py: the frames fused in a TSDF); .bin for the panel
    preview.png     three views of it for the panel
    grid.npz        the voxel grid at the end (what was seen / not)
    placements.json final transforms in mm and alignment decisions by shot (raw poses stay intact)
    result.json     numbers + why the scan stopped
"""
import json
import os
import time

import numpy as np

from rawshan.core.paths import OBJECTS_DIR


def new_folder() -> str:
    d = os.path.join(OBJECTS_DIR, time.strftime("%Y%m%d_%H%M%S"))
    os.makedirs(d, exist_ok=True)
    return d


def save_shot(folder: str, k: int, cap: dict, pose, T_base_depth):
    import cv2
    d = os.path.join(folder, f"shot_{k:02d}")
    os.makedirs(d, exist_ok=True)
    np.save(os.path.join(d, "depth_mm.npy"), np.asarray(cap["depth_mm"], dtype=np.float32))
    if cap.get("color_bgr") is not None:
        cv2.imwrite(os.path.join(d, "color.png"), cap["color_bgr"])
    if cap.get("ir_gray") is not None:
        cv2.imwrite(os.path.join(d, "ir.png"), cap["ir_gray"])
    with open(os.path.join(d, "meta.json"), "w", encoding="utf-8") as f:
        json.dump(dict(pose=[float(v) for v in pose], T_base_depth=np.asarray(T_base_depth).tolist(),
                       intrinsics=cap["intr"]), f, indent=1)


def save_preview(path: str, pts_mm: np.ndarray, table: dict):
    """Top / front / side views of the object (heights above the table in colour)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from rawshan.scan.object.table import height
    p = np.asarray(pts_mm, dtype=float)
    if len(p) > 60000:
        p = p[np.random.default_rng(0).choice(len(p), 60000, replace=False)]
    h = height(table, p) if len(p) else p[:, 2]
    fig, ax = plt.subplots(1, 3, figsize=(12, 4))
    for a, (i, j, t) in zip(ax, ((0, 1, "сверху (X, Y)"), (0, 2, "спереди (X, Z)"), (1, 2, "сбоку (Y, Z)"))):
        if len(p):
            a.scatter(p[:, i], p[:, j], c=h, s=0.3, cmap="viridis")
        a.set_title(t)
        a.set_aspect("equal")
        a.set_xlabel("мм")
    fig.tight_layout()
    fig.savefig(path, dpi=90)
    plt.close(fig)


def save_result(folder: str, model, result: dict):
    import open3d as o3d
    name = os.path.basename(folder)
    placements = {f"shot_{k:02d}": dict(T_base_depth=T.tolist(), icp=info)
                  for k, (T, info) in enumerate(zip(model.placements, model.icp), 1)}
    with open(os.path.join(folder, "placements.json"), "w", encoding="utf-8") as f:
        json.dump(placements, f, indent=1, allow_nan=False)
    part = model.part_pts()
    if len(part):
        cloud = model.cloud()
        o3d.io.write_point_cloud(os.path.join(folder, "model.ply"), cloud)
        save_preview(os.path.join(folder, "preview.png"), part, model.table)
        result["preview"] = f"/rawshan/objects/{name}/preview.png"
        result["model"] = f"/rawshan/objects/{name}/model.ply"
        from rawshan.scan.object import mesh as M
        t0 = time.monotonic()
        try:
            result.update(M.build_and_save(folder, model, cloud))
        except Exception as e:                       # the cloud is the result; a mesh that failed is not fatal
            result["mesh_error"] = str(e)[:200]
        result["mesh_s"] = round(time.monotonic() - t0, 1)
    if model.grid is not None:
        np.savez_compressed(os.path.join(folder, "grid.npz"), s=model.grid.s, hit=model.grid.hit, lo=model.grid.lo, res=model.grid.res,
                            part=model.main_mask if model.main_mask is not None else np.zeros(0, bool))
    with open(os.path.join(folder, "result.json"), "w", encoding="utf-8") as f:
        json.dump(result, f, indent=2, ensure_ascii=False)


def list_scans(limit: int = 30) -> list:
    out = []
    try:
        names = sorted((n for n in os.listdir(OBJECTS_DIR) if os.path.isdir(os.path.join(OBJECTS_DIR, n))), reverse=True)
    except OSError:
        return out
    for n in names:
        p = os.path.join(OBJECTS_DIR, n, "result.json")
        if os.path.isfile(p):
            try:
                with open(p, encoding="utf-8") as f:
                    out.append(json.load(f))
            except (OSError, ValueError):
                continue
        if len(out) >= limit:
            break
    return out
