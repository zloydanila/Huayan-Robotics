"""Fixed depth pattern of the camera ("wiggle"): a small, repeatable depth
error that depends only on the PIXEL position (vertical bands a few tenths of
a mm, typical for structured-light sensors). It is the same in every frame,
so on a grid scan it shows up as seams: the same wall point is seen by two
frames at different pixels -> two different depths.

Calibration (self-calibration from ordinary grid scans, no target needed):
for every 4 mm wall cell seen by two frames i, j of a scan
    h_i + P(pixel_i) + a_i + b_i*s + c_i*t  =  h_j + P(pixel_j) + a_j + b_j*s + c_j*t
P = the pattern on a coarse pixel grid (bilinear), a/b/c = per-frame offset and
tilt (leftover registration error). The wall itself cancels. Solved over many
scans at once with a smoothness prior; a pattern that's periodic with exactly
the grid step is invisible to one scan, scans with different steps fill it in.

Every equation touches only 14 unknowns (4+4 pattern nodes, 3+3 frame
parameters), so the normal equations are accumulated sparsely (bincount).

Use: depth_corrected = apply_pattern(depth_mm) before back-projection.
P is stored as "towards the camera" mm, i.e. corrected depth = depth - P.
"""
import os

import numpy as np

PATTERN_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "depth_pattern.npz")
GRID_U, GRID_V = 40, 25          # pattern nodes across the 1280 x 800 frame
NPAT = GRID_U * GRID_V
SMOOTH = 10.0                    # weight of the 2nd-difference prior (tuned on held-out scans 2026-11-18)
RIDGE = 3.0                      # weight of the "pattern ~ 0" prior (per node)
HUBER_MM = 0.3
CHUNK = 40000


def _bilinear_rows(pu, pv):
    """Indices (k, 4) and weights (k, 4) of the pattern nodes for normalized pixel coords in [-0.5, 0.5]."""
    x = np.clip((pu + 0.5) * (GRID_U - 1), 0, GRID_U - 1 - 1e-9)
    y = np.clip((pv + 0.5) * (GRID_V - 1), 0, GRID_V - 1 - 1e-9)
    x0, y0 = np.floor(x).astype(np.int64), np.floor(y).astype(np.int64)
    fx, fy = x - x0, y - y0
    idx = np.stack([y0 * GRID_U + x0, y0 * GRID_U + x0 + 1, (y0 + 1) * GRID_U + x0, (y0 + 1) * GRID_U + x0 + 1], 1)
    w = np.stack([(1 - fx) * (1 - fy), fx * (1 - fy), (1 - fx) * fy, fx * fy], 1)
    return idx, w


def overlap_observations(cells_per_frame: list, s_centers: list):
    """From seam_adjust._frame_cells() output of ONE scan: arrays describing
    every (cell, frame i, frame j) overlap equation."""
    by_cell = {}
    for f, cells in enumerate(cells_per_frame):
        for k, val in cells.items():
            by_cell.setdefault(k, []).append((f, val))
    rows = []
    for obs in by_cell.values():
        for x in range(len(obs)):
            for y in range(x + 1, len(obs)):
                (i, vi), (j, vj) = obs[x], obs[y]
                rows.append((i, j, vi[0], vj[0], vi[1], vi[2], vi[3], vi[4], vj[3], vj[4]))
    r = np.array(rows, dtype=np.float64)
    sc = np.array(s_centers)
    return dict(i=r[:, 0].astype(int), j=r[:, 1].astype(int), hi=r[:, 2], hj=r[:, 3], s=r[:, 4], t=r[:, 5],
                pui=r[:, 6], pvi=r[:, 7], puj=r[:, 8], pvj=r[:, 9], sc=sc, nf=len(cells_per_frame))


def _sparse_rows(ob, frame_base):
    """(cols (m,14), vals (m,14), b (m,)) for one scan; frame_base = column of this scan's frame 0."""
    ii, wi = _bilinear_rows(ob["pui"], ob["pvi"])
    jj, wj = _bilinear_rows(ob["puj"], ob["pvj"])
    fi, fj, sc = ob["i"], ob["j"], ob["sc"]
    ds_i, dt_i = (ob["s"] - sc[fi, 0]) / 100.0, (ob["t"] - sc[fi, 1]) / 100.0
    ds_j, dt_j = (ob["s"] - sc[fj, 0]) / 100.0, (ob["t"] - sc[fj, 1]) / 100.0
    one = np.ones_like(ds_i)
    bi, bj = frame_base + 3 * fi, frame_base + 3 * fj
    cols = np.concatenate([ii, jj, np.stack([bi, bi + 1, bi + 2, bj, bj + 1, bj + 2], 1)], 1)
    vals = np.concatenate([wi, -wj, np.stack([one, ds_i, dt_i, -one, -ds_j, -dt_j], 1)], 1)
    return cols, vals, ob["hj"] - ob["hi"]


def _accumulate(AtA, Atb, cols, vals, b, w, tot):
    for a in range(0, len(b), CHUNK):
        c, v, bb, ww = cols[a:a + CHUNK], vals[a:a + CHUNK], b[a:a + CHUNK], w[a:a + CHUNK]
        key = (c[:, :, None] * tot + c[:, None, :]).ravel()
        prod = (ww[:, None, None] * v[:, :, None] * v[:, None, :]).ravel()
        AtA += np.bincount(key, prod, minlength=tot * tot).reshape(tot, tot)
        Atb += np.bincount(c.ravel(), (ww * bb)[:, None].repeat(c.shape[1], 1).ravel() * v.ravel(), minlength=tot)


def _residual(cols, vals, b, x):
    return (vals * x[cols]).sum(axis=1) - b


def _huber(r):
    a = np.abs(r)
    return np.where(a <= HUBER_MM, 1.0, HUBER_MM / np.maximum(a, 1e-9))


def _pattern_prior(tot):
    rows = []
    for y in range(GRID_V):
        for x in range(1, GRID_U - 1):
            r = np.zeros(tot); r[y * GRID_U + x - 1] = 1; r[y * GRID_U + x] = -2; r[y * GRID_U + x + 1] = 1
            rows.append(SMOOTH * r)
    for y in range(1, GRID_V - 1):
        for x in range(GRID_U):
            r = np.zeros(tot); r[(y - 1) * GRID_U + x] = 1; r[y * GRID_U + x] = -2; r[(y + 1) * GRID_U + x] = 1
            rows.append(SMOOTH * r)
    # mean / linear trend of the pattern = a frame offset / tilt -> pinned to 0
    gx, gy = np.meshgrid(np.linspace(-0.5, 0.5, GRID_U), np.linspace(-0.5, 0.5, GRID_V))
    for g in (np.ones(NPAT), gx.ravel(), gy.ravel()):
        r = np.zeros(tot); r[:NPAT] = 1e3 * g / NPAT
        rows.append(r)
    # amplitude prior: modes the overlaps barely see (large smooth bowls, empty corners) stay near 0
    ridge = np.zeros((NPAT, tot))
    ridge[np.arange(NPAT), np.arange(NPAT)] = RIDGE
    return np.vstack([np.array(rows), ridge])


def _frame_gauge(tot, base, nf):
    """Each scan: frame offsets / tilts sum to zero (the scan as a whole stays put)."""
    rows = []
    for c in range(3):
        r = np.zeros(tot); r[base + c: base + 3 * nf: 3] = 1e3
        rows.append(r)
    return np.array(rows)


def fit_pattern(scans: list, iters: int = 4):
    """scans: list of overlap_observations() dicts. Returns (pattern GRID_V x GRID_U,
    [(rms before, rms after) per scan])."""
    bases, tot = [], NPAT
    for ob in scans:
        bases.append(tot)
        tot += 3 * ob["nf"]
    rows = [_sparse_rows(ob, base) for ob, base in zip(scans, bases)]
    P = np.vstack([_pattern_prior(tot)] + [_frame_gauge(tot, base, ob["nf"]) for ob, base in zip(scans, bases)])
    PtP = P.T @ P
    weights = [np.ones(len(b)) for _, _, b in rows]
    x = np.zeros(tot)
    for _ in range(iters):
        AtA, Atb = PtP.copy(), np.zeros(tot)
        for (c, v, b), w in zip(rows, weights):
            _accumulate(AtA, Atb, c, v, b, w, tot)
        x = np.linalg.solve(AtA + 1e-9 * np.eye(tot), Atb)
        weights = [_huber(_residual(c, v, b, x)) for c, v, b in rows]
    rms = [(float(np.sqrt(np.mean(b ** 2))), float(np.sqrt(np.mean(_residual(c, v, b, x) ** 2)))) for c, v, b in rows]
    return x[:NPAT].reshape(GRID_V, GRID_U), rms


def frame_fit_rms(ob, pattern=None, iters: int = 4):
    """Overlap disagreement of ONE scan after fitting only its per-frame
    offsets/tilts, with the pattern held FIXED (None = no pattern) -- the test
    for a pattern calibrated on OTHER scans. Returns (rms, p95) in mm."""
    tot = NPAT + 3 * ob["nf"]
    c, v, b = _sparse_rows(ob, NPAT)
    fixed = np.zeros(tot)
    if pattern is not None:
        fixed[:NPAT] = pattern.ravel()
    b2 = b - _residual(c, v, np.zeros(len(b)), fixed)        # move the known pattern to the right side
    # pattern columns are fixed: zero them out of the unknown part
    vf = np.where(c < NPAT, 0.0, v)
    G = _frame_gauge(tot, NPAT, ob["nf"])
    w = np.ones(len(b))
    for _ in range(iters):
        AtA, Atb = G.T @ G, np.zeros(tot)
        _accumulate(AtA, Atb, c, vf, b2, w, tot)
        AtA[:NPAT, :NPAT] += np.eye(NPAT)                  # unused block
        y = np.linalg.solve(AtA + 1e-9 * np.eye(tot), Atb)
        r = _residual(c, vf, b2, y)
        w = _huber(r)
    return float(np.sqrt(np.mean(r ** 2))), float(np.percentile(np.abs(r), 95))


def pattern_image(pattern: np.ndarray, width: int = 1280, height: int = 800) -> np.ndarray:
    """Full-resolution pattern (mm, towards the camera), bilinear like the fit."""
    import cv2
    xs = np.clip((np.arange(width) + 0.5) / width * (GRID_U - 1), 0, GRID_U - 1).astype(np.float32)
    ys = np.clip((np.arange(height) + 0.5) / height * (GRID_V - 1), 0, GRID_V - 1).astype(np.float32)
    mx, my = np.meshgrid(xs, ys)
    return cv2.remap(pattern.astype(np.float32), mx, my, cv2.INTER_LINEAR)


def save_pattern(pattern: np.ndarray, path: str = PATTERN_FILE, **meta):
    np.savez(path, pattern=pattern, grid=np.array([GRID_U, GRID_V]), **{k: np.asarray(v) for k, v in meta.items()})


_cache = {}


def load_pattern_image(path: str = PATTERN_FILE, width: int = 1280, height: int = 800):
    """Full-res pattern or None if the camera hasn't been calibrated."""
    key = (path, width, height)
    if key not in _cache:
        if not os.path.exists(path):
            _cache[key] = None
        else:
            d = np.load(path)
            _cache[key] = pattern_image(d["pattern"], width, height)
    return _cache[key]


def apply_pattern(depth_mm: np.ndarray, path: str = PATTERN_FILE) -> np.ndarray:
    """depth - pattern where depth is valid; unchanged if no calibration file."""
    img = load_pattern_image(path, depth_mm.shape[1], depth_mm.shape[0])
    if img is None:
        return depth_mm
    return np.where(depth_mm > 0, depth_mm - img, 0).astype(depth_mm.dtype)
