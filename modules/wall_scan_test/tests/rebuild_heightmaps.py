"""Rebuild the heightmaps of saved scans and walls with the current wall_heightmap.py.

Needed once after 2026-11-26: before that the plane normal from RANSAC pointed either
way at random, so some saved maps are INVERTED (bumps drawn as dips, the fill plan
computed for the inverted wall) and mirrored left-right. This recomputes, from the
saved clouds, heightmap.npz + heightmap.png and the numbers in result.json / wall.json,
and deletes the caches built on the old maps (fill plans, relief, trajectories, PDF);
the page recomputes them on demand.

    .\\.venv\\Scripts\\python.exe modules\\wall_scan_test\\tests\\rebuild_heightmaps.py           # all
    .\\.venv\\Scripts\\python.exe modules\\wall_scan_test\\tests\\rebuild_heightmaps.py 20261126_033559
"""
import glob
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
MOD = os.path.dirname(HERE)
REPO = os.path.dirname(os.path.dirname(MOD))
sys.path.insert(0, MOD)
sys.path.insert(0, os.path.join(REPO, "modules", "ferret", "tests", "single_shot"))

import numpy as np  # noqa: E402
import open3d as o3d  # noqa: E402

from wall_heightmap import compute_wall_heightmap, CELL_SIZE_MM  # noqa: E402
from fill_plan import save_heightmap_npz  # noqa: E402
from report import save_heightmap_png, wall_stats  # noqa: E402

RUNS = os.path.join(HERE, "debug_runs")
WALLS = os.path.join(HERE, "walls")
CACHES = ("fill_*.json", "fill_*.png", "relief.png", "trajectory_*.json", "trajectory_*.png",
          "report.pdf", "report.png", "report_p2.png")


def _drop_caches(d):
    for pat in CACHES:
        for f in glob.glob(os.path.join(d, pat)):
            os.remove(f)


def _hm(d, ply, weights_file=None):
    w = None
    if weights_file and os.path.isfile(os.path.join(d, weights_file)):
        w = np.load(os.path.join(d, weights_file)).astype(np.float32)
    hm = compute_wall_heightmap(o3d.io.read_point_cloud(os.path.join(d, ply)), weights=w)
    save_heightmap_npz(hm, os.path.join(d, "heightmap.npz"), CELL_SIZE_MM)
    return hm


def rebuild_run(d):
    if not os.path.isfile(os.path.join(d, "stitched.ply")):
        return "нет stitched.ply -- пропуск"
    old = None
    if os.path.isfile(os.path.join(d, "heightmap.npz")):
        old = np.load(os.path.join(d, "heightmap.npz"))["heightmap_mm"]
    hm = _hm(d, "stitched.ply", "stitched_weights.npy")
    save_heightmap_png(hm["heightmap_mm"], hm["extent_mm"], os.path.join(d, "heightmap.png"))
    st = wall_stats(hm["heightmap_mm"])
    rj = os.path.join(d, "result.json")
    if os.path.isfile(rj):
        with open(rj, encoding="utf-8") as f:
            r = json.load(f)
        r.update(std_mm=round(st["std_mm"], 2), p05_mm=round(st["p05_mm"], 2), p95_mm=round(st["p95_mm"], 2))
        with open(rj, "w", encoding="utf-8") as f:
            json.dump(r, f, indent=2, ensure_ascii=False)
    _drop_caches(d)
    return _verdict(old, hm["heightmap_mm"])


def rebuild_wall(d):
    if not os.path.isfile(os.path.join(d, "merged.ply")):
        return "нет merged.ply -- пропуск"
    old = None
    if os.path.isfile(os.path.join(d, "heightmap.npz")):
        old = np.load(os.path.join(d, "heightmap.npz"))["heightmap_mm"]
    hm = _hm(d, "merged.ply")
    u0, u1, v0, v1 = hm["extent_mm"]
    save_heightmap_png(hm["heightmap_mm"], hm["extent_mm"], os.path.join(d, "heightmap.png"),
                       title_prefix=f"стена {u1 - u0:.0f}×{v1 - v0:.0f} мм   ")
    st = wall_stats(hm["heightmap_mm"])
    wj = os.path.join(d, "wall.json")
    with open(wj, encoding="utf-8") as f:
        w = json.load(f)
    if w.get("result"):
        w["result"].update(std_mm=st["std_mm"], p05_mm=st["p05_mm"], p95_mm=st["p95_mm"],
                           size_mm=[round(u1 - u0), round(v1 - v0)])
        with open(wj, "w", encoding="utf-8") as f:
            json.dump(w, f, indent=2, ensure_ascii=False)
    _drop_caches(d)
    return _verdict(old, hm["heightmap_mm"])


def _verdict(old, new):
    """Was the old map inverted / mirrored? Compare as is, flipped in sign, mirrored."""
    if old is None or old.shape != new.shape:
        return "пересчитана"
    def corr(a, b):
        m = np.isfinite(a) & np.isfinite(b)
        if m.sum() < 100:
            return 0.0
        a, b = a[m] - a[m].mean(), b[m] - b[m].mean()
        return float((a * b).sum() / np.sqrt((a * a).sum() * (b * b).sum() + 1e-12))
    best = max([("была верной", corr(old, new)), ("была ИНВЕРТИРОВАНА", corr(-old, new)),
                ("была отзеркалена", corr(old[:, ::-1], new)), ("была ИНВЕРТИРОВАНА и отзеркалена", corr(-old[:, ::-1], new))],
               key=lambda x: x[1])
    return f"{best[0]} (corr {best[1]:.2f})"


def main():
    only = set(sys.argv[1:])
    for d in sorted(glob.glob(os.path.join(RUNS, "*"))):
        name = os.path.basename(d)
        if os.path.isdir(d) and (not only or name in only):
            print(f"скан  {name}: {rebuild_run(d)}", flush=True)
    for d in sorted(glob.glob(os.path.join(WALLS, "*"))):
        name = os.path.basename(d)
        if os.path.isdir(d) and (not only or name in only):
            print(f"стена {name}: {rebuild_wall(d)}", flush=True)


if __name__ == "__main__":
    main()
