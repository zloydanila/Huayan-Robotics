"""Repeatability check: compares two grid scans of the same wall area (e.g.
the second made with `run_wall_scan.py --repeat <first> --shift 50 0`).

How:
  1. Both stitched clouds are brought into scan A's frame using ONLY the
     robot: the TCP pose of each scan's first capture (shot_01/meta.json)
     -- same seed formula the stitch uses (pose_graph_stitch.register_pair).
     No registration between the two scans, so the result also tests the
     robot-pose -> camera-shift mapping itself.
  2. One plane is fitted to scan A; both scans are rasterized on the SAME
     2mm grid as signed distance to that plane (mm).
  3. B - A per cell. A constant offset/tilt between the runs (whole-scan
     depth bias) is fitted and removed -- what remains is the shape
     difference: that's the repeatability number.
  4. In-plane offset search: shift B's map against A's by up to
     +/-SEARCH_MM and find where they agree best. If the robot-pose mapping
     is right, the best shift is ~0. If a sign were wrong, the best match
     would sit about twice the corner shift away.

Seams that belong to the WALL show up identically in both maps and cancel
in B - A; seams that come from the stitch follow each scan's own frame grid
and show up in the difference as stripes (one set per scan).

Usage (from the repo root):
    .\\.venv\\Scripts\\python.exe modules\\wall_scan_test\\tests\\compare_scans.py debug_runs\\<A> debug_runs\\<B>
"""
import argparse
import json
import os
import sys

import numpy as np
import open3d as o3d

_HERE = os.path.dirname(os.path.abspath(__file__))
_WALL_SCAN_DIR = os.path.dirname(_HERE)
_MODULES_DIR = os.path.dirname(_WALL_SCAN_DIR)
for _p in (_WALL_SCAN_DIR, os.path.join(_MODULES_DIR, "ferret", "tests", "single_shot")):
    sys.path.insert(0, _p)

from plane_deviation import fit_plane, signed_distances  # noqa: E402
from wall_heightmap import build_plane_basis, project_to_plane_2d  # noqa: E402

CELL_MM = 2.0
SEARCH_MM = 60.0
VOXEL_M = 0.001


def resolve(run_dir: str) -> str:
    if os.path.isdir(run_dir):
        return os.path.abspath(run_dir)
    alt = os.path.join(_HERE, run_dir)
    if os.path.isdir(alt):
        return alt
    alt = os.path.join(_HERE, "debug_runs", run_dir)
    if os.path.isdir(alt):
        return alt
    raise SystemExit(f"Нет папки прогона: {run_dir}")


PLY_NAME = "stitched.ply"


def load_run(run_dir: str):
    plan = json.load(open(os.path.join(run_dir, "scan_plan.json"), encoding="utf-8"))
    meta_path = os.path.join(run_dir, "shot_01", "meta.json")
    if not os.path.exists(meta_path):
        raise SystemExit(f"{run_dir}: нет shot_01/meta.json (скан снят до сохранения поз) -- сравнение невозможно")
    pose0 = json.load(open(meta_path))["pose"]
    ply = os.path.join(run_dir, PLY_NAME)
    if not os.path.exists(ply):
        raise SystemExit(f"{run_dir}: нет {PLY_NAME}")
    pcd = o3d.io.read_point_cloud(ply).voxel_down_sample(VOXEL_M)
    return plan, pose0, pcd


def bin_median(uv: np.ndarray, vals: np.ndarray, u0: float, v0: float, nu: int, nv: int) -> np.ndarray:
    iu = np.floor((uv[:, 0] - u0) / CELL_MM).astype(np.int64)
    iv = np.floor((uv[:, 1] - v0) / CELL_MM).astype(np.int64)
    ok = (iu >= 0) & (iu < nu) & (iv >= 0) & (iv < nv)
    flat = iv[ok] * nu + iu[ok]
    v = vals[ok]
    order = np.argsort(flat)
    flat, v = flat[order], v[order]
    uniq, start = np.unique(flat, return_index=True)
    end = np.append(start[1:], len(flat))
    out = np.full(nu * nv, np.nan)
    for k, s, e in zip(uniq, start, end):
        out[k] = np.median(v[s:e])
    return out.reshape(nv, nu)


def detrend(diff: np.ndarray):
    """Least-squares plane a*u + b*v + c over valid cells; returns (residual, (a, b, c)) with a, b in mm/cell."""
    vv, uu = np.nonzero(np.isfinite(diff))
    A = np.c_[uu, vv, np.ones_like(uu)].astype(float)
    coef, *_ = np.linalg.lstsq(A, diff[vv, uu], rcond=None)
    gv, gu = np.mgrid[0:diff.shape[0], 0:diff.shape[1]]
    return diff - (coef[0] * gu + coef[1] * gv + coef[2]), coef


def shift_search(ha: np.ndarray, hb: np.ndarray, max_cells: int):
    """RMS of (B shifted by (du, dv) cells) - A over the overlap, mean removed, for every shift."""
    best = None
    grid = {}
    h, w = ha.shape
    for dv in range(-max_cells, max_cells + 1):
        for du in range(-max_cells, max_cells + 1):
            a = ha[max(0, dv):h + min(0, dv), max(0, du):w + min(0, du)]
            b = hb[max(0, -dv):h + min(0, -dv), max(0, -du):w + min(0, -du)]
            d = b - a
            d = d[np.isfinite(d)]
            if d.size < 2000:
                continue
            rms = float(np.sqrt(np.mean((d - d.mean()) ** 2)))
            grid[(du, dv)] = rms
            if best is None or rms < best[0]:
                best = (rms, du, dv)
    return best, grid


def main():
    ap = argparse.ArgumentParser(description="Repeatability: compare two scans of the same area")
    ap.add_argument("run_a")
    ap.add_argument("run_b")
    ap.add_argument("--png", default="compare.png", help="картинка сравнения (в папку B)")
    ap.add_argument("--ply", default="stitched.ply", help="какое облако брать из обеих папок")
    args = ap.parse_args()
    global PLY_NAME
    PLY_NAME = args.ply

    dir_a, dir_b = resolve(args.run_a), resolve(args.run_b)
    plan_a, pose_a, pcd_a = load_run(dir_a)
    plan_b, pose_b, pcd_b = load_run(dir_b)
    cal_a, cal_b = plan_a["calibration"], plan_b["calibration"]
    # The pose seed below uses only the axes and the distance sign; the wall_x / wall_y SIGNS only
    # set the walking direction (which corner is "first"), so they may differ between runs.
    if (cal_a["distance"]["axis"], cal_a["distance"]["sign"]) != (cal_b["distance"]["axis"], cal_b["distance"]["sign"]):
        raise SystemExit("Калибровки сканов различаются (distance) -- сравнивать по позам руки нельзя")
    for key in ("x_axis", "y_axis"):
        if plan_a["plan"][key] != plan_b["plan"][key]:
            raise SystemExit(f"Планы сканов различаются ({key}) -- сравнивать по позам руки нельзя")
    if cal_a.get("saved_at") != cal_b.get("saved_at"):
        print(f"[!] Калибровки сохранены в разное время ({cal_a.get('saved_at')} / {cal_b.get('saved_at')}) -- "
              "если робот или камера сдвигались между сканами, результат недостоверен")

    x_axis, y_axis = plan_a["plan"]["x_axis"], plan_a["plan"]["y_axis"]
    d_axis, d_sign = cal_a["distance"]["axis"], cal_a["distance"]["sign"]
    dx = pose_b[x_axis] - pose_a[x_axis]
    dy = pose_b[y_axis] - pose_a[y_axis]
    dd = pose_b[d_axis] - pose_a[d_axis]
    shift = np.array([-dx, -dy, -d_sign * dd]) / 1000.0  # same seed as register_pair(source=B, target=A)
    pcd_b.translate(shift)
    print(f"A: {os.path.basename(dir_a)}  B: {os.path.basename(dir_b)}")
    print(f"Сдвиг B относительно A по руке: вдоль ряда {dx:+.1f} мм, между рядами {dy:+.1f} мм, к стене {dd:+.1f} мм")

    plane, _, _ = fit_plane(pcd_a, distance_threshold=0.01)
    n = np.asarray(plane[:3], dtype=float)
    u, v = build_plane_basis(n / np.linalg.norm(n))
    pa, pb = np.asarray(pcd_a.points), np.asarray(pcd_b.points)
    uva, uvb = project_to_plane_2d(pa, plane, u, v), project_to_plane_2d(pb, plane, u, v)
    za, zb = signed_distances(pa, plane) * 1000.0, signed_distances(pb, plane) * 1000.0

    lo = np.minimum(uva.min(axis=0), uvb.min(axis=0))
    hi = np.maximum(uva.max(axis=0), uvb.max(axis=0))
    nu, nv = int(np.ceil((hi[0] - lo[0]) / CELL_MM)) + 1, int(np.ceil((hi[1] - lo[1]) / CELL_MM)) + 1
    ha = bin_median(uva, za, lo[0], lo[1], nu, nv)
    hb = bin_median(uvb, zb, lo[0], lo[1], nu, nv)

    diff = hb - ha
    both = np.isfinite(diff)
    if both.sum() < 2000:
        raise SystemExit("Сканы почти не перекрываются -- сравнивать нечего")
    resid, coef = detrend(diff)
    r = resid[both]
    area = both.sum() * CELL_MM * CELL_MM / 100.0  # mm² -> cm²
    print(f"\nОбщая площадь: {area:.0f} см² ({both.sum()} клеток по {CELL_MM:.0f} мм)")
    print(f"Разница B - A как есть: медиана {np.median(diff[both]):+.2f} мм")
    print(f"  общий сдвиг/наклон между прогонами (убран): {coef[2]:+.2f} мм, "
          f"{coef[0] / CELL_MM * 1000:+.2f} / {coef[1] / CELL_MM * 1000:+.2f} мм на метр")
    print(f"ПОВТОРЯЕМОСТЬ ФОРМЫ (после вычета): std {r.std():.2f} мм, 90% в пределах "
          f"{np.percentile(r, 5):+.2f}..{np.percentile(r, 95):+.2f} мм, |разница| 99% < {np.percentile(np.abs(r), 99):.2f} мм")

    best, grid = shift_search(ha, hb, int(SEARCH_MM / CELL_MM))
    rms0 = grid.get((0, 0), float("nan"))
    print(f"\nЛучшее совпадение карт при сдвиге B на ({best[1] * CELL_MM:+.0f}, {best[2] * CELL_MM:+.0f}) мм: "
          f"rms {best[0]:.2f} мм (при нулевом сдвиге {rms0:.2f} мм)")
    far = [grid[k] for k in grid if max(abs(k[0]), abs(k[1])) * CELL_MM >= 20]
    sharp = bool(far) and min(far) > 1.3 * best[0]
    if far:
        print(f"  для сравнения, при сдвигах >= 20 мм rms не меньше {min(far):.2f} мм "
              f"({'чёткий минимум' if sharp else 'минимум размытый -- рельеф слишком плавный'})")
    if not sharp:
        print("  => направление прикидки по руке ПО ЭТИМ ДАННЫМ НЕ ПРОВЕРИТЬ: поверхность слишком плавная, "
              "карты совпадают почти одинаково при любом сдвиге. Нужна поверхность с выраженными метками.")
    elif abs(best[1]) * CELL_MM <= 6 and abs(best[2]) * CELL_MM <= 6:
        print("  => прикидка по руке ставит сканы правильно (чёткое лучшее совпадение около нуля)")
    else:
        print("  => [!] чёткое лучшее совпадение далеко от нуля -- проверить знаки/оси прикидки по руке")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    ext = (lo[0], lo[0] + nu * CELL_MM, lo[1], lo[1] + nv * CELL_MM)
    vmax = float(np.nanpercentile(np.abs(np.r_[ha[np.isfinite(ha)], hb[np.isfinite(hb)]]), 98))
    fig, axs = plt.subplots(3, 1, figsize=(10, 11))
    for ax, img, title, lim in ((axs[0], ha, "A", vmax), (axs[1], hb, "B (placed by robot pose)", vmax),
                                (axs[2], np.where(both, resid, np.nan), "B - A, offset/tilt removed", 1.0)):
        im = ax.imshow(img, extent=ext, origin="lower", cmap="RdBu_r", vmin=-lim, vmax=lim, interpolation="nearest")
        ax.set_title(title); ax.set_xlabel("mm"); ax.set_ylabel("mm"); fig.colorbar(im, ax=ax, label="mm")
    fig.tight_layout()
    out = os.path.join(dir_b, args.png)
    fig.savefig(out, dpi=90)
    print(f"\nКартинка: {out}")


if __name__ == "__main__":
    main()
