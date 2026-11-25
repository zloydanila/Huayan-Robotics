"""Plaster fill plan from a wall heightmap: how thick the plaster layer has to
be at every point so the finished wall is FLAT, and how much material that is.

Idea (what a plasterer does with beacons / a rule):
  * the heightmap is the wall's deviation from its best-fit plane, + towards
    the camera (bumps), - away from it (dips);
  * the finished surface is a plane PARALLEL to that best fit, placed so that
    even the highest bump is still covered by the minimum layer:
        target = top + min_layer,  top = a high percentile of the heights
    (a percentile, not the max: a few noisy cells at the frame edges must not
    push the whole wall out by millimetres);
  * layer thickness at a cell = target - height. Volume = sum(thickness * cell area).

Cells above `top` (the last fraction of a percent) get less than the minimum
layer -- they are reported as "protrusions": cut them down, or accept a
thinner layer there.

What it does NOT do (yet): the target plane is parallel to the scan's own
best-fit plane, not to true vertical -- plumb needs the camera-to-flange
calibration (rigid mount), which isn't there yet.
"""
import os

import numpy as np

DEFAULT_MIN_LAYER_MM = 5.0      # typical minimum for gypsum base plaster
TOP_PERCENTILE = 99.5           # "highest bump" ignoring the noisiest 0.5% of cells
EDGE_TRIM_MM = 8.0              # frame-edge depth is the noisiest -- drop a thin border of the map
MAX_LAYER_MM = 30.0             # thicker than this -> usually two passes (gypsum), reported separately
KG_PER_LITRE = 0.85             # gypsum plaster consumption ~8.5 kg/m2 per 10 mm (Rotband-like)
PLAN_VERSION = 5                # bump when the maths changes -> cached fill_*.json are recomputed
NOT_WALL_MM = 50.0              # farther than this from the plane = not the wall (opening, object) -> excluded.
                                # 15 mm (first try) cut away a REAL 45 mm bulge (scan 2026-11-18 10:01): real walls
                                # deviate by several cm, which is exactly what plaster is for
NOT_WALL_GROW_MM = 6.0          # ... plus this much around it (the transition is smeared by the depth filter)
OTHER_SURFACE_MM = 15.0         # a region this far off the wall, at the map edge, behind a STEEP edge = another
OTHER_SURFACE_SLOPE = 1.0       # surface (inside corner, reveal, pilaster): median slope of its transition > 45 deg.
                                # Scan 2026-11-26: a pilaster at the corner, +47 mm, transition slope 1.6 -> the plan
                                # raised the whole wall 5 cm. A real 45 mm bulge (2026-11-18 10:01) rises at 0.2.
OTHER_SURFACE_MAX_W_MM = 60.0   # ... and only a NARROW strip glimpsed at the edge: the pilaster was 38 mm wide, 2% of
OTHER_SURFACE_MAX_FRAC = 0.10   # the map. Real steps of the wall are steep too, but 25-27 cm wide, 35-40% of the map
                                # (2026-11-26 04:09, 2026-11-18 10:01 / 10:09) -- the area the operator chose: wall.


def _clean(h: np.ndarray, cell_mm: float):
    """Valid-cell mask minus a thin border, and a 5x5 median of the heights
    (kills single-cell speckle; the plan is about mm-scale over cm, not cells)."""
    import cv2
    valid = np.isfinite(h)
    k = max(1, int(round(EDGE_TRIM_MM / cell_mm)))
    mask = cv2.erode(valid.astype(np.uint8), np.ones((2 * k + 1, 2 * k + 1), np.uint8)) > 0
    filled = np.where(valid, h, np.nanmedian(h)).astype(np.float32)
    smooth = cv2.medianBlur(filled, 5).astype(np.float64)
    return mask, np.where(mask, smooth, np.nan)


def _other_surfaces(h: np.ndarray, mask: np.ndarray, cell_mm: float) -> np.ndarray:
    """Cells of another surface seen at the map edge: a region > OTHER_SURFACE_MM off the wall
    (either way) that touches the map border and is joined to the wall by a steep edge --
    plus that edge itself. A bulge of the wall rises gradually and stays."""
    import cv2
    out = np.zeros_like(mask)
    if int(mask.sum()) < 100:
        return out
    g = np.where(mask, h, np.nanmedian(h[mask])).astype(np.float32)
    gx = cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3) / (8 * cell_mm)
    gy = cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3) / (8 * cell_mm)
    slope = np.hypot(gx, gy)
    med = float(np.median(g[mask]))
    border = mask & ~(cv2.erode(mask.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0)
    border[0, :] = border[-1, :] = border[:, 0] = border[:, -1] = True
    near = max(3, int(round(30.0 / cell_mm)))           # the transition is looked for within 3 cm of the region
    for sign in (1, -1):
        off = sign * (g - med)
        n, lab, st, _ = cv2.connectedComponentsWithStats((mask & (off > OTHER_SURFACE_MM)).astype(np.uint8), 8)
        for k in range(1, n):
            comp = lab == k
            if st[k, cv2.CC_STAT_AREA] < 20 or not (comp & border).any():
                continue
            narrow = min(st[k, cv2.CC_STAT_WIDTH], st[k, cv2.CC_STAT_HEIGHT]) * cell_mm <= OTHER_SURFACE_MAX_W_MM
            if not narrow or st[k, cv2.CC_STAT_AREA] > OTHER_SURFACE_MAX_FRAC * mask.sum():
                continue                                # a big part of the scanned area: a step of the wall itself
            zone = cv2.dilate(comp.astype(np.uint8), np.ones((2 * near + 1,) * 2, np.uint8)) > 0
            trans = mask & zone & (off > 3.0) & ~comp
            if not trans.any() or float(np.median(slope[trans])) <= OTHER_SURFACE_SLOPE:
                continue
            out |= comp | (trans & (slope > 0.5 * OTHER_SURFACE_SLOPE))
    return out


def compute_fill_plan(heightmap_mm: np.ndarray, cell_mm: float = 2.0, min_layer_mm: float = DEFAULT_MIN_LAYER_MM,
                      max_layer_mm: float = MAX_LAYER_MM, kg_per_litre: float = KG_PER_LITRE) -> dict:
    """Returns dict(thickness_mm=2D array (NaN = no data), plus summary numbers)."""
    import cv2
    mask, h = _clean(np.asarray(heightmap_mm, dtype=np.float64), cell_mm)
    if int(mask.sum()) < 100:
        raise ValueError("слишком мало данных на карте для расчёта")
    # not the wall: plywood edge and what's behind it, a door frame, a box... far off the plane
    med = float(np.median(h[mask]))
    far = mask & (np.abs(h - med) > NOT_WALL_MM)
    if far.any():
        k = max(1, int(round(NOT_WALL_GROW_MM / cell_mm)))
        far = cv2.dilate(far.astype(np.uint8), np.ones((2 * k + 1, 2 * k + 1), np.uint8)) > 0
    other = _other_surfaces(h, mask & ~far, cell_mm)
    if other.any():
        k = max(1, int(round(NOT_WALL_GROW_MM / cell_mm)))
        far = far | (cv2.dilate(other.astype(np.uint8), np.ones((2 * k + 1, 2 * k + 1), np.uint8)) > 0)
    not_wall_cm2 = float((far & mask).sum()) * cell_mm * cell_mm / 100.0
    mask = mask & ~far
    h = np.where(mask, h, np.nan)
    n = int(mask.sum())
    if n < 100:
        raise ValueError("слишком мало данных на карте для расчёта")
    vals = h[mask]
    top = float(np.percentile(vals, TOP_PERCENTILE))
    target = top + min_layer_mm
    t = target - h                                  # NaN outside mask
    tv = t[mask]
    cell_area_mm2 = cell_mm * cell_mm
    area_m2 = n * cell_area_mm2 / 1e6
    litres = float(tv.clip(min=0).sum() * cell_area_mm2 / 1e6)  # mm^3 -> L
    thin = tv < min_layer_mm - 1e-9
    thick = tv > max_layer_mm
    return dict(
        thickness_mm=t,
        not_wall_mask=far,                          # cells excluded as not the wall (opening, object, another surface)
        min_layer_mm=float(min_layer_mm),
        target_offset_mm=round(target, 2),          # finished surface, mm in front of the best-fit plane
        top_mm=round(top, 2), low_mm=round(float(vals.min()), 2),
        t_min_mm=round(float(tv.min()), 1), t_mean_mm=round(float(tv.mean()), 1),
        t_p95_mm=round(float(np.percentile(tv, 95)), 1), t_max_mm=round(float(tv.max()), 1),
        area_m2=round(area_m2, 3),
        litres=round(litres, 2),
        kg=round(litres * kg_per_litre, 2),
        kg_per_m2=round(litres * kg_per_litre / area_m2, 2) if area_m2 > 0 else 0.0,
        protrusion_cm2=round(float(thin.sum()) * cell_area_mm2 / 100.0, 1),
        protrusion_max_mm=round(float((min_layer_mm - tv[thin]).max()), 1) if thin.any() else 0.0,
        thick_cm2=round(float(thick.sum()) * cell_area_mm2 / 100.0, 1),
        not_wall_cm2=round(not_wall_cm2, 1),
        # wall relief WITHOUT the excluded parts (the scan's own stats include them)
        h_p05_mm=round(float(np.percentile(vals, 5)) - med, 2), h_p95_mm=round(float(np.percentile(vals, 95)) - med, 2),
        h_std_mm=round(float(vals.std()), 2),
        max_layer_mm=float(max_layer_mm),
    )


def plan_summary(plan: dict) -> dict:
    """The JSON-safe part (no arrays)."""
    return {k: v for k, v in plan.items() if k not in ("thickness_mm", "not_wall_mask")}


def save_fill_png(plan: dict, extent_mm, path: str):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t = plan["thickness_mm"]
    u0, u1, v0, v1 = extent_mm
    w_in = 8.0
    h_in = max(3.0, min(10.0, w_in * (v1 - v0) / max(u1 - u0, 1.0) + 1.0))
    fig, ax = plt.subplots(figsize=(w_in, h_in))
    hi = max(plan["t_p95_mm"], plan["min_layer_mm"] + 1.0)
    cmap = plt.get_cmap("YlOrBr").copy()
    cmap.set_under("#d61f69")       # protrusions: less than the minimum layer
    im = ax.imshow(t, extent=extent_mm, origin="lower", cmap=cmap, vmin=plan["min_layer_mm"] - 1e-6, vmax=hi,
                   interpolation="nearest")
    ax.set_title(f"слой {plan['t_min_mm']:.1f}…{plan['t_max_mm']:.1f} мм (в среднем {plan['t_mean_mm']:.1f})   "
                 f"{plan['litres']:.2f} л ≈ {plan['kg']:.1f} кг на {plan['area_m2']:.2f} м²")
    ax.set_xlabel("вдоль стены, мм")
    ax.set_ylabel("вверх, мм")
    cb = fig.colorbar(im, ax=ax, extend="min")
    cb.set_label(f"толщина штукатурки, мм (розовое — тоньше {plan['min_layer_mm']:.0f} мм)")
    fig.tight_layout()
    fig.savefig(path, dpi=100)
    plt.close(fig)


# --- per-run cache (used by the web server and the offline tool) -------------

def load_heightmap(run_dir: str):
    """(heightmap_mm, extent_mm, cell_mm) for a scan folder: heightmap.npz if
    the scan saved one, else rebuilt from stitched.ply once and cached."""
    npz = os.path.join(run_dir, "heightmap.npz")
    if not os.path.exists(npz):
        ply = os.path.join(run_dir, "stitched.ply")
        if not os.path.exists(ply):
            raise FileNotFoundError("в папке скана нет ни heightmap.npz, ни stitched.ply")
        import open3d as o3d
        from wall_heightmap import compute_wall_heightmap, CELL_SIZE_MM
        wf = os.path.join(run_dir, "stitched_weights.npy")
        hm = compute_wall_heightmap(o3d.io.read_point_cloud(ply),
                                    weights=np.load(wf).astype(np.float32) if os.path.isfile(wf) else None)
        save_heightmap_npz(hm, npz, CELL_SIZE_MM)
    d = np.load(npz)
    return d["heightmap_mm"], tuple(float(x) for x in d["extent_mm"]), float(d["cell_mm"])


def save_heightmap_npz(hm: dict, path: str, cell_mm: float):
    np.savez_compressed(path, heightmap_mm=hm["heightmap_mm"].astype(np.float32),
                        extent_mm=np.asarray(hm["extent_mm"], dtype=np.float64), cell_mm=np.float64(cell_mm))


def fill_plan_for_run(run_dir: str, min_layer_mm: float = DEFAULT_MIN_LAYER_MM) -> dict:
    """Computes the plan, writes fill_<layer>mm.png + fill_<layer>mm.json next
    to the scan (cached), returns the summary with "png" = the file name."""
    import json
    name = f"fill_{min_layer_mm:g}mm"
    js = os.path.join(run_dir, name + ".json")
    if os.path.exists(js):
        with open(js, encoding="utf-8") as f:
            cached = json.load(f)
        if cached.get("v") == PLAN_VERSION:
            return cached
    h, extent, cell = load_heightmap(run_dir)
    plan = compute_fill_plan(h, cell, min_layer_mm)
    save_fill_png(plan, extent, os.path.join(run_dir, name + ".png"))
    out = plan_summary(plan)
    out["png"] = name + ".png"
    out["v"] = PLAN_VERSION
    with open(js, "w", encoding="utf-8") as f:
        json.dump(out, f, indent=2, ensure_ascii=False)
    return out
