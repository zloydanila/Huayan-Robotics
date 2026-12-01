"""Data for the 3D wall view (apps/web/static/wall3d.js): the heightmap thinned out
to <= max_cells per side, plus the fill plan and small-detail map on the same grid."""
import math

import numpy as np

MAX_CELLS = 250
RELIEF_RIM_MM = 10.0   # small-detail layer: cells this close to the scan border are dropped (edge spikes)


def thin_step(shape, max_cells: int = MAX_CELLS) -> int:
    """Every k-th cell so that the longer side has at most max_cells cells (k >= 1)."""
    longest = max(shape)
    return max(1, math.ceil(longest / max_cells))


def erode(mask: np.ndarray, n: int) -> np.ndarray:
    """True only where the cell and all cells within n steps (4-neighbourhood, repeated) are True."""
    m = np.asarray(mask, dtype=bool).copy()
    for _ in range(n):
        e = m.copy()
        e[1:, :] &= m[:-1, :]
        e[:-1, :] &= m[1:, :]
        e[:, 1:] &= m[:, :-1]
        e[:, :-1] &= m[:, 1:]
        e[0, :] = e[-1, :] = False
        e[:, 0] = e[:, -1] = False
        m = e
    return m


def thin(a: np.ndarray, step: int) -> np.ndarray:
    """Every step-th row and column."""
    return a[::step, ::step]


def to_list(a: np.ndarray, digits: int = 1) -> list:
    """2D array -> list of rows, rounded; NaN -> None (JSON has no NaN)."""
    rows = np.round(np.asarray(a, dtype=np.float64), digits).tolist()
    return [[None if math.isnan(v) else v for v in row] for row in rows]


def _stat(values, fn) -> float:
    """nanmin / nanmax rounded to 0.1 mm as a plain float; None if there is no data at all."""
    if not np.any(np.isfinite(values)):
        return None
    return round(float(fn(values)), 1)


def surface_payload(h, extent, cell_mm, thickness=None, relief=None, max_cells: int = MAX_CELLS) -> dict:
    """dict(nx, ny, cell_mm (after thinning), extent_mm, height, thickness, relief, h_min, h_max).
    Rows go up the wall (row 0 = bottom, like the heightmap), columns go along it."""
    h = np.asarray(h)
    step = thin_step(h.shape, max_cells)
    ht = thin(h, step)
    ny, nx = ht.shape

    def layer(a):
        return to_list(thin(np.asarray(a), step)) if a is not None else None

    return {
        "nx": int(nx),
        "ny": int(ny),
        "cell_mm": float(cell_mm) * step,
        "extent_mm": [float(x) for x in extent],
        "height": to_list(ht),
        "thickness": layer(thickness),
        "relief": layer(relief),
        "h_min": _stat(ht, np.nanmin),
        "h_max": _stat(ht, np.nanmax),
    }


def surface_for_folder(folder: str, layer_mm: float = 5.0) -> dict:
    """Scan or wall folder (with heightmap.npz or stitched.ply) -> surface_payload,
    with the fill plan for the given minimum layer and the small-detail map."""
    from rawshan.processes.plaster.fill_plan import load_heightmap, compute_fill_plan
    from rawshan.scan.relief import local_relief, EDGE_MM
    h, extent, cell = load_heightmap(folder)
    thickness = compute_fill_plan(h, cell, layer_mm)["thickness_mm"]
    relief = local_relief(h, cell)
    relief = np.where(np.abs(relief) > EDGE_MM, np.nan, relief)   # same edge cut as the 2D map (relief.py)
    # the running median is one-sided near the scan border -> spikes there; drop a thin rim of the detail layer
    relief = np.where(erode(np.isfinite(h), max(1, int(round(RELIEF_RIM_MM / cell)))), relief, np.nan)
    out = surface_payload(h, extent, cell, thickness=thickness, relief=relief)
    out["layer_mm"] = float(layer_mm)
    return out