"""Local relief: the small stuff (dimples, bumps, sags of a few mm) with the big
shape of the wall (bulges, steps of several cm, overall bow) taken out.

local = height - running median of height over a WINDOW_MM square.

A running median, not a blur: it follows a smooth shape, but a sharp step
stays sharp in the median (half the window is on each side right at the edge
and it flips), so subtracting it leaves no halo of tens of mm around the edge
of a bulge -- which a Gaussian / mean would. Features narrower than about
half the window come out at their full depth.
"""
import os

import numpy as np

WINDOW_MM = 60.0          # features up to ~30 mm across show at full depth
EDGE_MM = 6.0             # |local| above this = the edge of a big shape (step / bulge rim), not a small defect
CHUNK_ROWS = 24           # rows per block of the sliding median (memory)


def running_median(h: np.ndarray, cell_mm: float, window_mm: float = WINDOW_MM) -> np.ndarray:
    k = max(3, int(round(window_mm / cell_mm)) | 1)       # odd window in cells
    r = k // 2
    hp = np.pad(h.astype(np.float32), r, mode="constant", constant_values=np.nan)
    out = np.full(h.shape, np.nan, dtype=np.float32)
    win = np.lib.stride_tricks.sliding_window_view(hp, (k, k))   # (H, W, k, k) view, no copy
    import warnings
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)   # all-NaN windows outside the scan
        for y0 in range(0, h.shape[0], CHUNK_ROWS):
            y1 = min(h.shape[0], y0 + CHUNK_ROWS)
            out[y0:y1] = np.nanmedian(win[y0:y1].reshape(y1 - y0, h.shape[1], -1), axis=2)
    return out


def local_relief(h: np.ndarray, cell_mm: float = 2.0, window_mm: float = WINDOW_MM) -> np.ndarray:
    h = np.asarray(h, dtype=np.float64)
    loc = h - running_median(h, cell_mm, window_mm)
    return np.where(np.isfinite(h), loc, np.nan)


def save_relief_png(folder: str, window_mm: float = WINDOW_MM) -> dict:
    """relief.png next to heightmap.npz (scan or wall folder); returns stats."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from rawshan.scan.wall_heightmap import load_heightmap
    h, extent, cell = load_heightmap(folder)
    loc = local_relief(h, cell, window_mm)
    edge = np.isfinite(loc) & (np.abs(loc) > EDGE_MM)
    v = loc[np.isfinite(loc) & ~edge]
    lim = max(0.5, float(np.percentile(np.abs(v), 99)))
    p01, p99 = float(np.percentile(v, 0.5)), float(np.percentile(v, 99.5))
    u0, u1, v0, v1 = extent
    w_in = 8.0
    h_in = max(3.0, min(10.0, w_in * (v1 - v0) / max(u1 - u0, 1.0) + 1.0))
    fig, ax = plt.subplots(figsize=(w_in, h_in))
    ax.imshow(np.where(edge, 1.0, np.nan), extent=extent, origin="lower", cmap="Greys", vmin=0, vmax=2.5,
              interpolation="nearest")
    im = ax.imshow(np.where(edge, np.nan, loc), extent=extent, origin="lower", cmap="RdBu_r", vmin=-lim, vmax=lim,
                   interpolation="nearest")
    ax.set_title(f"ямы до {p01:+.1f} мм, бугры до {p99:+.1f} мм" + ("   (серое — край ступеньки)" if edge.any() else ""),
                 fontsize=11)
    ax.set_xlabel("вдоль стены, мм")
    ax.set_ylabel("вверх, мм")
    fig.colorbar(im, ax=ax, label="отклонение от местной поверхности, мм")
    fig.tight_layout()
    fig.savefig(os.path.join(folder, "relief.png"), dpi=100)
    plt.close(fig)
    return dict(png="relief.png", dip_mm=round(p01, 2), bump_mm=round(p99, 2), scale_mm=round(lim, 2),
                window_mm=window_mm, edge_cm2=round(float(edge.sum()) * cell * cell / 100.0, 1))
