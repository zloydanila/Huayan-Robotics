"""Application path from the plaster fill plan: where the nozzle goes and how
much it lays down at every point.

Model (machine plastering, one nozzle/trowel of a fixed width):
  * horizontal strips, one nozzle width apart, bottom -> top, serpentine
    (left->right, then right->left on the next strip);
  * along a strip the path is sampled every SAMPLE_MM; at each sample the
    thickness to lay is the MEAN of the fill plan over the strip band x sample
    (so the volume of the path = the volume of the plan);
  * a spot that needs more than `pass_mm` gets it in several passes ("layers"):
    pass k lays clip(t - k*pass_mm, 0, pass_mm). Each pass is a full
    serpentine of its own -- the previous one has to set first;
  * where there is no wall (no data, not-wall mask) or nothing to lay, the
    strip is broken into separate strokes; between strokes the tool travels
    (no material).

Coordinates are the heightmap's: u along the wall, v up, mm (the same axes as
on every map). The tool keeps the finished-surface distance -- mapping to the
robot base is the executor's job (needs hand-eye; see trajectory JSON "frame").
Flow rate = thickness x width x speed: that's what the pump has to deliver.
"""
import json
import math
import os
import sys

import numpy as np

DEFAULT_WIDTH_MM = 60.0         # strip (nozzle / trowel) width
DEFAULT_PASS_MM = 10.0          # max thickness laid in one pass
DEFAULT_SPEED_MM_S = 100.0      # tool speed while laying
TRAVEL_SPEED_MM_S = 200.0       # moving between strokes, no material
SAMPLE_MM = 10.0                # path sampling step along a strip
MIN_LAY_MM = 0.3                # thinner than this = nothing to lay there
MIN_VALID = 0.3                 # a sample needs this share of plan cells with data
BRIDGE_MM = 30.0                # a hole in the data this short inside a strip is crossed laying
                                # (interpolated thickness) instead of breaking the stroke
WIDTHS_MM = (40.0, 60.0, 100.0)
PASSES_MM = (5.0, 10.0, 20.0)
TRAJ_VERSION = 3


def _block_means(t: np.ndarray, extent, cell_mm: float, v_lo: float, v_hi: float, u_edges: np.ndarray):
    """Per sample: (mean of t over band [v_lo, v_hi) x [u_edges[i], u_edges[i+1]) -- NaN if too
    little data --, share of that band x sample area that IS wall with data: volume = mean x share x area)."""
    u0, _, v0, _ = extent
    r0 = max(0, int(math.floor((v_lo - v0) / cell_mm)))
    r1 = min(t.shape[0], int(math.ceil((v_hi - v0) / cell_mm)))
    out = np.full(len(u_edges) - 1, np.nan)
    cover = np.zeros(len(u_edges) - 1)
    if r1 <= r0:
        return out, cover
    band = t[r0:r1]
    for i in range(len(u_edges) - 1):
        c0 = max(0, int(math.floor((u_edges[i] - u0) / cell_mm)))
        c1 = min(t.shape[1], int(math.ceil((u_edges[i + 1] - u0) / cell_mm)))
        if c1 <= c0:
            continue
        blk = band[:, c0:c1]
        ok = np.isfinite(blk)
        share = ok.sum() * cell_mm * cell_mm / ((v_hi - v_lo) * (u_edges[i + 1] - u_edges[i]))
        if share >= MIN_VALID:
            out[i] = float(blk[ok].clip(min=0).mean())
            cover[i] = min(1.0, float(share))
    return out, cover


def _sample_levels(level_map, extent, cell_mm: float, v_lo: float, v_hi: float, u_edges: np.ndarray) -> np.ndarray:
    """Per sample: the wall level under it (fill_plan level_map: the majority level > 0),
    0 = the edge between levels, -1 = no data. None map -> everything level 1."""
    n = len(u_edges) - 1
    if level_map is None:
        return np.ones(n, dtype=int)
    u0, _, v0, _ = extent
    r0 = max(0, int(math.floor((v_lo - v0) / cell_mm)))
    r1 = min(level_map.shape[0], int(math.ceil((v_hi - v0) / cell_mm)))
    out = np.full(n, -1, dtype=int)
    if r1 <= r0:
        return out
    band = level_map[r0:r1]
    for i in range(n):
        c0 = max(0, int(math.floor((u_edges[i] - u0) / cell_mm)))
        c1 = min(level_map.shape[1], int(math.ceil((u_edges[i + 1] - u0) / cell_mm)))
        if c1 <= c0:
            continue
        blk = band[:, c0:c1].ravel()
        pos = blk[blk > 0]
        if pos.size:
            out[i] = int(np.bincount(pos).argmax())
        elif (blk == 0).any():
            out[i] = 0
    return out


def _bridge_holes(lay: np.ndarray, max_len: int, levels: np.ndarray = None) -> np.ndarray:
    """NaN runs of <= max_len samples between two samples that are laid -> linear interpolation --
    only over missing data (-1) on ONE level: never across the edge between two levels."""
    lay = lay.copy()
    i, n = 0, len(lay)
    while i < n:
        if np.isfinite(lay[i]):
            i += 1
            continue
        j = i
        while j < n and not np.isfinite(lay[j]):
            j += 1
        same = levels is None or (levels[i - 1] == levels[j] and np.isin(levels[i:j], (-1, levels[j])).all())             if 0 < i and j < n else False
        if 0 < i and j < n and j - i <= max_len and lay[i - 1] > MIN_LAY_MM and lay[j] > MIN_LAY_MM and same:
            lay[i:j] = np.interp(np.arange(i, j), [i - 1, j], [lay[i - 1], lay[j]])
        i = j
    return lay


def plan_trajectory(thickness_mm: np.ndarray, extent_mm, cell_mm: float, width_mm: float = DEFAULT_WIDTH_MM,
                    pass_mm: float = DEFAULT_PASS_MM, speed_mm_s: float = DEFAULT_SPEED_MM_S,
                    travel_mm_s: float = TRAVEL_SPEED_MM_S, level_map=None, level_surface_mm=None) -> dict:
    """Returns dict(passes=[{"pass": k, "strokes": [{"v": mm, "level": n, "surface_mm": mm,
    "pts": [[u, mm_to_lay, share], ...]}]}], + summary). level_map / level_surface_mm (fill_plan):
    a stroke never crosses the edge between two levels (a pilaster and the wall), and carries the
    finished surface of its level (mm in front of the reference plane) -- the nozzle's standoff."""
    t = np.asarray(thickness_mm, dtype=np.float64)
    u0, u1, v0, v1 = (float(x) for x in extent_mm)
    n_rows = max(1, int(math.ceil((v1 - v0) / width_mm - 1e-6)))
    n_samp = max(1, int(math.ceil((u1 - u0) / SAMPLE_MM - 1e-6)))
    u_edges = np.linspace(u0, u0 + n_samp * SAMPLE_MM, n_samp + 1)
    u_mid = 0.5 * (u_edges[:-1] + u_edges[1:])
    du = float(u_edges[1] - u_edges[0])
    rows = []
    for r in range(n_rows):
        lo = v0 + r * width_mm
        rows.append((lo + 0.5 * width_mm, _block_means(t, (u0, u1, v0, v1), cell_mm, lo, lo + width_mm, u_edges),
                     _sample_levels(level_map, (u0, u1, v0, v1), cell_mm, lo, lo + width_mm, u_edges)))
    t_max = max((float(np.nanmax(T)) for _, (T, _c), _l in rows if np.isfinite(T).any()), default=0.0)
    surf = dict(level_surface_mm or {})
    n_pass = max(1, int(math.ceil(t_max / pass_mm - 1e-9))) if t_max > MIN_LAY_MM else 0

    passes = []
    lay_len = travel_len = 0.0
    vol_mm3 = 0.0
    max_flow = 0.0
    pos = None
    for k in range(n_pass):
        strokes = []
        for ri, (v, (T, C), LV) in enumerate(rows):
            lay = np.clip(T - k * pass_mm, 0.0, pass_mm)           # NaN stays NaN
            lay = _bridge_holes(lay, int(BRIDGE_MM // SAMPLE_MM), LV)
            on = np.isfinite(lay) & (lay > MIN_LAY_MM)
            segs, i = [], 0
            while i < len(on):
                if not on[i]:
                    i += 1
                    continue
                j = i + 1
                lvl = LV[i] if LV[i] > 0 else None
                while j < len(on) and on[j]:
                    if LV[j] > 0 and lvl is not None and LV[j] != lvl:
                        break                                       # the edge to another level: a new stroke
                    if lvl is None and LV[j] > 0:
                        lvl = LV[j]
                    j += 1
                lvl = int(lvl or 1)
                segs.append((lvl, [[round(float(u_mid[q]), 1), round(float(lay[q]), 2), round(float(C[q]), 2)]
                                   for q in range(i, j)]))
                i = j
            if ri % 2:                                              # serpentine: every other strip right -> left
                segs = [(lv, s[::-1]) for lv, s in segs[::-1]]
            for lvl, s in segs:
                strokes.append(dict(v=round(v, 1), level=lvl, surface_mm=surf.get(lvl), pts=s))
        for s in strokes:
            a = (s["pts"][0][0], s["v"])
            b = (s["pts"][-1][0], s["v"])
            if pos is not None:
                travel_len += math.hypot(a[0] - pos[0], a[1] - pos[1])
            lay_len += abs(b[0] - a[0]) + du                          # each sample covers du of wall
            th = np.array([p[1] for p in s["pts"]])
            vol_mm3 += float(sum(p[1] * p[2] for p in s["pts"])) * du * width_mm
            max_flow = max(max_flow, float(th.max()) * width_mm * speed_mm_s)
            pos = b
        if strokes:
            passes.append({"pass": k + 1, "strokes": strokes})

    lay_s = lay_len / speed_mm_s
    travel_s = travel_len / travel_mm_s
    return dict(
        passes=passes,
        frame="heightmap: u along the wall, v up, mm; pts = [u, mm to lay, share of the strip that is wall]",
        width_mm=float(width_mm), pass_mm=float(pass_mm), speed_mm_s=float(speed_mm_s), travel_mm_s=float(travel_mm_s),
        sample_mm=round(du, 2), strips=n_rows,
        n_passes=len(passes), n_strokes=sum(len(p["strokes"]) for p in passes),
        lay_m=round(lay_len / 1000, 2), travel_m=round(travel_len / 1000, 2),
        time_s=round(lay_s + travel_s), lay_time_s=round(lay_s), travel_time_s=round(travel_s),
        litres=round(vol_mm3 / 1e6, 2),
        max_flow_l_min=round(max_flow * 60 / 1e6, 2),
    )


def traj_summary(tr: dict) -> dict:
    return {k: v for k, v in tr.items() if k != "passes"}


def save_trajectory_png(tr: dict, thickness_mm: np.ndarray, extent_mm, path: str):
    """One panel per pass: what that pass lays (colour) + the path (line), travel moves dashed."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    u0, u1, v0, v1 = extent_mm
    passes = tr["passes"] or [{"pass": 1, "strokes": []}]
    n = len(passes)
    cols = 1 if n == 1 else 2
    nrow = int(math.ceil(n / cols))
    w_in = 8.0 if cols == 1 else 12.0
    panel_h = max(2.2, min(7.0, (w_in / cols) * (v1 - v0) / max(u1 - u0, 1.0)))
    fig, axs = plt.subplots(nrow, cols, figsize=(w_in, panel_h * nrow + 0.9), squeeze=False, layout="constrained")
    cmap = plt.get_cmap("YlOrBr").copy()
    cmap.set_bad("#e8e8e8")
    t = np.asarray(thickness_mm, dtype=np.float64)
    im = None
    pos = None
    for idx, p in enumerate(passes):
        ax = axs[idx // cols][idx % cols]
        k = p["pass"] - 1
        lay = np.clip(t - k * tr["pass_mm"], 0, tr["pass_mm"])
        im = ax.imshow(np.where(lay > MIN_LAY_MM, lay, np.nan), extent=extent_mm, origin="lower", cmap=cmap,
                       vmin=0, vmax=tr["pass_mm"], interpolation="nearest")
        for s in p["strokes"]:
            us = [q[0] for q in s["pts"]]
            if pos is not None:
                ax.plot([pos[0], us[0]], [pos[1], s["v"]], ls=(0, (2, 2)), color="#3790fc", lw=0.8)
            ax.plot(us, [s["v"]] * len(us), color="#1b2a3a", lw=1.4)
            pos = (us[-1], s["v"])
        if p["strokes"]:
            s0 = p["strokes"][0]
            ax.plot(s0["pts"][0][0], s0["v"], "o", color="#2e9e44", ms=6)
        ax.set_xlim(u0, u1)
        ax.set_ylim(v0, v1)
        ax.set_title(f"проход {p['pass']}: до {tr['pass_mm']:.0f} мм, {len(p['strokes'])} мазков", fontsize=10)
        ax.tick_params(labelsize=8)
    for idx in range(n, nrow * cols):
        axs[idx // cols][idx % cols].set_axis_off()
    fig.suptitle(f"полоса {tr['width_mm']:.0f} мм · {tr['n_passes']} прох. · {tr['lay_m']} м нанесения · "
                 f"~{_fmt_time(tr['time_s'])} · {tr['litres']} л · подача до {tr['max_flow_l_min']} л/мин", fontsize=11)
    if im is not None:
        cb = fig.colorbar(im, ax=axs.ravel().tolist(), shrink=0.9)
        cb.set_label("слой за проход, мм")
    fig.savefig(path, dpi=100)
    plt.close(fig)


def _fmt_time(s: float) -> str:
    s = int(round(s))
    return f"{s // 60} мин {s % 60:02d} с" if s >= 60 else f"{s} с"


def _calib_stamp(run_dir: str = None) -> str:
    """Changes when the camera calibration on the arm appears / is redone -> cached paths are recomputed."""
    d = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "hand_eye")
    parts = []
    for f in ("hand_eye.json", "color_depth.json", "aim_correction.json"):
        fp = os.path.join(d, f)
        parts.append(f"{os.path.getmtime(fp):.0f}" if os.path.isfile(fp) else "-")
    if run_dir is not None:     # re-found after the robot moved -> the path is in the new base
        import sys
        sys.path.insert(0, d)
        import to_base as TB
        fp = os.path.join(TB.scan_dir_for(run_dir), "relocalized.json")
        parts.append(f"{os.path.getmtime(fp):.0f}" if os.path.isfile(fp) else "-")
    return "/".join(parts)


def _add_base_coordinates(tr: dict, run_dir: str):
    """With the camera calibrated on the arm (modules/hand_eye: hand_eye.json + color_depth.json),
    every stroke gets its points in the ROBOT BASE (mm): on the finished surface of its level
    (u, v, surface_mm), plus the wall normal in the base -- the nozzle stands against it.
    Without calibration the path stays in map coordinates (tr["in_base"] says why)."""
    try:
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "hand_eye"))
        import to_base as TB
        T = TB.base_from_cloud(run_dir)
        frame = TB.map_frame(os.path.join(run_dir, "heightmap.npz")) if os.path.isfile(
            os.path.join(run_dir, "heightmap.npz")) else None
    except Exception as e:      # a broken calibration file must not break the plan
        tr["in_base"] = f"нет: {e}"
        return
    if T is None:
        tr["in_base"] = "нет: камера не откалибрована на руке (hand_eye.json + color_depth.json)"
        return
    if frame is None:
        tr["in_base"] = "нет: карта посчитана до 2026-11-26 -- пересчитайте (rebuild_heightmaps.py)"
        return
    for p in tr["passes"]:
        for st in p["strokes"]:
            u = np.array([q[0] for q in st["pts"]])
            h = np.full(len(u), float(st.get("surface_mm") or 0.0))
            st["base_mm"] = np.round(TB.map_to_base(T, frame, u, np.full(len(u), st["v"]), h), 2).tolist()
    tr["normal_base"] = np.round(TB.normal_in_base(T, frame), 5).tolist()
    tr["in_base"] = True
    rl = TB.relocalized(run_dir)
    tr["relocalized"] = None if rl is None else rl[1]


def trajectory_for_run(run_dir: str, min_layer_mm: float, width_mm: float = DEFAULT_WIDTH_MM,
                       pass_mm: float = DEFAULT_PASS_MM, speed_mm_s: float = DEFAULT_SPEED_MM_S,
                       plumb: bool = False) -> dict:
    """Computes (cached) trajectory_<...>.json (full path, for the executor) + .png next to the
    scan; returns the summary with "png" / "json" = file names."""
    from fill_plan import compute_fill_plan, load_heightmap
    name = f"trajectory_{min_layer_mm:g}mm_w{width_mm:g}_p{pass_mm:g}_s{speed_mm_s:g}" + ("_plumb" if plumb else "")
    js = os.path.join(run_dir, name + ".json")
    hm_npz = os.path.join(run_dir, "heightmap.npz")
    if os.path.exists(js) and (not os.path.exists(hm_npz) or os.path.getmtime(js) >= os.path.getmtime(hm_npz)):
        with open(js, encoding="utf-8") as f:
            cached = json.load(f)
        from fill_plan import PLAN_VERSION
        if (cached.get("v") == TRAJ_VERSION and cached.get("calib_stamp") == _calib_stamp(run_dir)
                and cached.get("plan_v") == PLAN_VERSION):
            out = traj_summary(cached)
            out.update(png=name + ".png", json=name + ".json")
            return out
    h, extent, cell = load_heightmap(run_dir)
    su = sv = 0.0
    if plumb:
        from fill_plan import plumb_slopes
        sl = plumb_slopes(run_dir)
        if sl is None:
            raise ValueError("«по отвесу» нужна калибровка камеры на руке (и карта после 26.11)")
        su, sv = sl
    plan = compute_fill_plan(h, cell, min_layer_mm, slope_u=su, slope_v=sv)
    tr = plan_trajectory(plan["thickness_mm"], extent, cell, width_mm, pass_mm, speed_mm_s,
                         level_map=plan.get("level_map"),
                         level_surface_mm={L["n"]: L["target_offset_mm"] for L in plan.get("levels") or []})
    tr["levels"] = plan.get("levels") or []
    _add_base_coordinates(tr, run_dir)
    tr["calib_stamp"] = _calib_stamp(run_dir)
    from fill_plan import PLAN_VERSION
    tr["plan_v"] = PLAN_VERSION              # a new plan (maths changed) -> a new path
    tr.update(v=TRAJ_VERSION, min_layer_mm=float(min_layer_mm), extent_mm=[round(float(x), 1) for x in extent])
    save_trajectory_png(tr, plan["thickness_mm"], extent, os.path.join(run_dir, name + ".png"))
    with open(js, "w", encoding="utf-8") as f:
        json.dump(tr, f, ensure_ascii=False)
    out = traj_summary(tr)
    out.update(png=name + ".png", json=name + ".json")
    return out
