r"""Поправка глубины Ferret по кадру -> calib/ferret_depth_flat.json. Рука не нужна: только сохранённые сканы.

Зачем (2026-12-18): на сканах герба соседние кадры расходились в перекрытиях на 0,3-0,4 мм -- у камеры своё
искажение по кадру (низ кадра «выше» верха, левый край до +0,3 мм), одинаковое от скана к скану. Скан
блокировался «расхождением кадров». Поправка снимается по самим перекрытиям: общая карта -- медиана сшитых
кадров, остаток каждого кадра усредняется по ячейкам кадра 16 x 16.

Сканы -- папки data/milling/surface_scan/<время>_mill (лучше 2-3 скана ровного листа, 9+ кадров, камера на
обычном расстоянии). Перекрепили камеру или сменили расстояние -- пересчитать.

    python -m experiments.milling.ferret_flat data/milling/surface_scan/20261217_134535_mill data/milling/surface_scan/20261218_085635_mill
    (--check -- только показать, насколько поправка уменьшает расхождения, файл не писать)
"""
import argparse
import glob
import json
import os
import tempfile
import time
import warnings
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from rawshan.processes.milling import scan_map as SM
from rawshan.processes.milling.surface_camera import Shot

BINS = 16


def load(folder):
    shots = []
    for d in sorted(glob.glob(os.path.join(folder, "shot_*"))):
        with open(os.path.join(d, "meta.json"), encoding="utf-8") as f:
            m = json.load(f)
        if m.get("blocked"):
            continue
        depth = (np.load(os.path.join(d, "depth.npz"))["depth"] / 20.0).astype(np.float32)
        shots.append(Shot(depth, SimpleNamespace(**m["intr"]), np.asarray(m["transform"], float), b""))
    return shots


def grid(shots):
    """Узлы по всем кадрам и смещение по Z, чтобы высоты были около нуля (sample_heights режет |z| > 30)."""
    pts = []
    for s in shots:
        v, u = np.nonzero(s.depth > 0)
        k = slice(None, None, max(1, len(u) // 5000))
        pts.append(s._project(u[k], v[k], s.depth[v[k], u[k]]))
    pts = np.concatenate(pts)
    lo, hi = np.percentile(pts[:, :2], [1, 99], axis=0)
    return (np.arange(lo[0], hi[0] + SM.STEP, SM.STEP), np.arange(lo[1], hi[1] + SM.STEP, SM.STEP),
            np.array([0.0, 0.0, float(np.median(pts[:, 2]))]))


def residuals(shots, field=None):
    """-> (сумма, счёт) остатков по ячейкам кадра и медиана p90 расхождений в перекрытиях пар."""
    xs, ys, off = grid(shots)
    H = [SM.sample_heights(s, xs, ys, off) for s in shots]
    dz, pairs = SM.stitch(H)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)
        ref = np.nanmedian(np.stack([h + d for h, d in zip(H, dz)]), axis=0)
    p90 = [float(np.percentile(np.abs(H[i][b] + dz[i] - H[j][b] - dz[j]), 90))
           for i, j, n, _ in pairs if n > 300 for b in [np.isfinite(H[i]) & np.isfinite(H[j])]]
    acc, cnt = np.zeros((BINS, BINS)), np.zeros((BINS, BINS))
    for s, d in zip(shots, dz):
        depth = SM.corrected_depth(s)
        v, u = np.nonzero((depth > 0) & (depth <= SM.MAX_DEPTH_MM))
        p = s._project(u, v, depth[v, u]) - off
        i = np.rint((p[:, 0] - xs[0]) / SM.STEP).astype(int)
        j = np.rint((p[:, 1] - ys[0]) / SM.STEP).astype(int)
        ok = (i >= 0) & (j >= 0) & (i < len(xs)) & (j < len(ys))
        r = p[ok, 2] + d - ref[j[ok], i[ok]]
        g = np.isfinite(r)
        bu = u[ok][g] * BINS // s.depth.shape[1]
        bv = v[ok][g] * BINS // s.depth.shape[0]
        np.add.at(acc, (bv, bu), r[g])
        np.add.at(cnt, (bv, bu), 1)
    return acc, cnt, float(np.median(p90)) if p90 else float("nan")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("scans", nargs="+")
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--iter", type=int, default=3)
    a = ap.parse_args()
    sets = [load(f) for f in a.scans]
    shape = sets[0][0].depth.shape
    fd, tmp = tempfile.mkstemp(suffix=".json")        # промежуточная поправка -- во временной папке ОС
    os.close(fd)
    bins = np.zeros((BINS, BINS))
    try:
        for it in range(a.iter):
            # каждый проход -- остаток уже с текущей поправкой: поправка уточняется
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump(dict(shape=list(shape), bins=bins.tolist()), f)
            with patch.object(SM, "FLAT_FILE", tmp):
                SM._FLAT.clear()
                acc, cnt, p90s = np.zeros((BINS, BINS)), np.zeros((BINS, BINS)), []
                for shots in sets:
                    s_, c, p90 = residuals(shots)
                    acc, cnt = acc + s_, cnt + c
                    p90s.append(p90)
            print(f"проход {it + 1}: расхождение в перекрытиях p90 " + ", ".join(f"{p:.2f}" for p in p90s) + " мм")
            bins = bins + np.where(cnt > 300 * len(sets), acc / np.maximum(cnt, 1), 0.0)
    finally:
        try:
            os.remove(tmp)
        except OSError:
            pass
        SM._FLAT.clear()
    print(f"поправка по кадру: от {bins.min():+.2f} до {bins.max():+.2f} мм")
    if a.check:
        return
    out = SM.FLAT_FILE
    with open(out, "w", encoding="utf-8") as f:
        json.dump(dict(version=1, created=time.strftime("%Y-%m-%d"), source=[os.path.basename(x) for x in a.scans],
                       note="Ferret: поправка глубины по кадру, мм (прибавить к глубине), сетка строки v x столбцы u",
                       shape=list(shape), bins=[[round(float(v), 3) for v in row] for row in bins]), f,
                  ensure_ascii=False)
    SM._FLAT.clear()
    for folder, shots in zip(a.scans, sets):
        print(f"{os.path.basename(folder)} с поправкой: p90 {residuals(shots)[2]:.2f} мм")
    print(f"записано: {out}")


if __name__ == "__main__":
    main()
