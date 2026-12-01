"""A picture of a scan's map WITHOUT axes (pixel = map cell, north up) for clicking a point in the panel.

Moved here from processes/plaster/path_follow.py (2026-12-02) unchanged: "point the camera at" is a
station feature, not a plaster one.
"""
import os

import numpy as np


def save_map_view(run_dir: str, mode: str = "shape") -> dict:
    """A picture of the map WITHOUT axes (pixel = map cell, north up) for clicking a point in the panel:
    'shape' = deviation from the wall plane (separate -/+ scales), 'detail' = small defects (relief).
    Returns dict(png, extent)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from rawshan.scan.wall_heightmap import load_heightmap
    h, ext, cell = load_heightmap(run_dir)
    if mode == "detail":
        from rawshan.scan.relief import local_relief
        h = local_relief(h, cell)
    v = h[np.isfinite(h)]
    lo = min(float(np.percentile(v, 0.5)), -0.3) if v.size else -1.0
    hi = max(float(np.percentile(v, 99.5)), 0.3) if v.size else 1.0
    x = np.where(h < 0, h / -lo, h / hi)
    rgba = plt.get_cmap("RdBu_r")((np.clip(x, -1, 1) + 1) / 2)
    rgba[~np.isfinite(h)] = (0.85, 0.85, 0.85, 1.0)
    name = f"map_view_{mode}.png"
    plt.imsave(os.path.join(run_dir, name), np.flipud(rgba))
    return dict(png=name, extent=[round(float(e), 1) for e in ext], lo_mm=round(lo, 1), hi_mm=round(hi, 1))
