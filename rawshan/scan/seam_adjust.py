"""Seam removal after stitching: per-frame height correction solved from the
overlaps ("block adjustment" of depth).

Why seams are left after the pose graph: every frame still carries a small
error along the wall normal -- a constant offset and a tilt of a few tenths
of a mm (registration can't pin them better on a smooth wall), plus the
sensor's own depth bowl (the same for every frame, in PIXEL coordinates).
Where frames overlap, the same piece of wall is measured twice, and the two
measurements disagree by exactly those errors -> visible steps at frame
borders.

What this does:
  1. puts every frame (already in the common frame via the pose graph) on
     one wall plane: in-plane coords (s, t) and height h along the normal;
  2. rasterizes each frame separately on a coarse grid (CELL_MM);
  3. for every cell seen by two frames i, j writes one equation
        h_i + corr_i = h_j + corr_j
     corr_i = a_i + b_i*s + c_i*t               (this frame's offset + tilt)
            + q1*pu^2 + q2*pu*pv + q3*pv^2       (sensor bowl, SHARED by all
                                                  frames, pu/pv = pixel position)
  4. solves all of them at once (least squares, robust re-weighting, gauge:
     corrections average to zero, so the wall as a whole stays where it was);
  5. moves every point along the normal by its frame's correction.

The real wall shape cancels out of every equation (both sides see the same
wall point), so it can't be "corrected away" -- only frame-to-frame
disagreement is.
"""
import logging

import numpy as np
import open3d as o3d

log = logging.getLogger("seam_adjust")

CELL_MM = 4.0           # coarse grid for the overlap equations
FEATHER_PX = 120        # weight ramps 0 -> 1 over this many pixels from the frame's edge (~33 mm on the wall)
FEATHER_MIN = 0.03      # never exactly 0: the outer border of a scan has only one frame
MIN_POINTS_PER_CELL = 3
HUBER_MM = 0.3          # residuals beyond this are down-weighted (dust, edge noise)
GAUGE_WEIGHT = 1e3


def _plane_basis(points_m: np.ndarray):
    """Least-squares plane through (a sample of) the merged points: origin,
    normal (pointing towards the camera = +z of frame 0 -> negative z), u, v."""
    rng = np.random.default_rng(0)
    pts = points_m[rng.choice(len(points_m), size=min(len(points_m), 200000), replace=False)]
    o = pts.mean(axis=0)
    _, _, vt = np.linalg.svd(pts - o, full_matrices=False)
    n = vt[2]
    if n[2] > 0:   # camera looks along +z; "+ height" = towards the camera
        n = -n
    u = vt[0]
    v = np.cross(n, u)
    return o, n, u, v


def _frame_cells(pts_cam_m: np.ndarray, pose: np.ndarray, o, n, u, v, intr, lo, cell_mm, shape):
    """Per-cell median height, mean (s, t), mean normalized pixel (pu, pv) of one frame."""
    pw = pts_cam_m @ pose[:3, :3].T + pose[:3, 3]
    d = pw - o
    s, t, h = (d @ u) * 1000.0, (d @ v) * 1000.0, (d @ n) * 1000.0
    z = pts_cam_m[:, 2]
    pu = (intr.fx * pts_cam_m[:, 0] / z + intr.cx) / intr.width - 0.5
    pv = (intr.fy * pts_cam_m[:, 1] / z + intr.cy) / intr.height - 0.5
    iu = np.floor((s - lo[0]) / cell_mm).astype(np.int64)
    iv = np.floor((t - lo[1]) / cell_mm).astype(np.int64)
    ok = (iu >= 0) & (iu < shape[1]) & (iv >= 0) & (iv < shape[0])
    flat = iv[ok] * shape[1] + iu[ok]
    order = np.lexsort((h[ok], flat))          # by cell, then by height: a cell's median is one or two reads
    flat = flat[order]
    cols = [x[ok][order] for x in (h, s, t, pu, pv)]
    uniq, start, counts = np.unique(flat, return_index=True, return_counts=True)
    keep = counts >= MIN_POINTS_PER_CELL
    out = {}
    hs = cols[0]
    a, c = start[keep], counts[keep]
    med = 0.5 * (hs[a + (c - 1) // 2] + hs[a + c // 2])
    sums = [np.add.reduceat(x, start)[keep] / counts[keep] for x in cols[1:]]
    for k, idx in enumerate(uniq[keep]):
        out[int(idx)] = (med[k], sums[0][k], sums[1][k], sums[2][k], sums[3][k])
    return out


def solve_corrections(cells_per_frame: list, s_centers: list, shared_bowl: bool = True, iters: int = 5):
    """Returns (params per frame [(a, b, c)], bowl (q1, q2, q3), stats dict)."""
    nf = len(cells_per_frame)
    nq = 3 if shared_bowl else 0
    npar = 3 * nf + nq
    rows, rhs = [], []
    all_cells = {}
    for i, cells in enumerate(cells_per_frame):
        for k, val in cells.items():
            all_cells.setdefault(k, []).append((i, val))

    def design(i, val, sign):
        h, s, t, pu, pv = val
        r = np.zeros(npar)
        sc, tc = s_centers[i]
        r[3 * i:3 * i + 3] = sign * np.array([1.0, (s - sc) / 100.0, (t - tc) / 100.0])
        if nq:
            r[3 * nf:] += sign * np.array([pu * pu, pu * pv, pv * pv]) * 10.0
        return r

    for k, obs in all_cells.items():
        if len(obs) < 2:
            continue
        for x in range(len(obs)):
            for y in range(x + 1, len(obs)):
                (i, vi), (j, vj) = obs[x], obs[y]
                rows.append(design(i, vi, 1.0) - design(j, vj, 1.0))
                rhs.append(vj[0] - vi[0])
    if not rows:
        raise ValueError("кадры не перекрываются -- выравнивать нечего")
    A = np.array(rows)
    b = np.array(rhs)
    # gauge: mean offset / tilts over frames = 0 (the wall as a whole doesn't move)
    G = np.zeros((3, npar))
    for i in range(nf):
        G[0, 3 * i] = G[1, 3 * i + 1] = G[2, 3 * i + 2] = 1.0
    w = np.ones(len(b))
    before = b.copy()
    for _ in range(iters):
        Aw = np.vstack([A * w[:, None], GAUGE_WEIGHT * G])
        bw = np.concatenate([b * w, np.zeros(3)])
        x, *_ = np.linalg.lstsq(Aw, bw, rcond=None)
        r = A @ x - b
        w = np.where(np.abs(r) <= HUBER_MM, 1.0, np.sqrt(HUBER_MM / np.maximum(np.abs(r), 1e-9)))
    after = A @ x - b
    params = [tuple(x[3 * i:3 * i + 3]) for i in range(nf)]
    bowl = tuple(x[3 * nf:] * 10.0) if nq else (0.0, 0.0, 0.0)
    stats = dict(pairs=len(b), before_rms_mm=float(np.sqrt(np.mean(before ** 2))),
                 after_rms_mm=float(np.sqrt(np.mean(after ** 2))),
                 before_p95_mm=float(np.percentile(np.abs(before), 95)),
                 after_p95_mm=float(np.percentile(np.abs(after), 95)))
    return params, bowl, stats


def frame_cells_all(frames_cam: list, abs_poses: list, intr, cell_mm: float = CELL_MM, return_plane: bool = False):
    """Per-frame coarse cells on one common wall plane (+ each frame's mean (s, t))."""
    pts_cam = [np.asarray(f.points) for f in frames_cam]
    world = np.vstack([p @ T[:3, :3].T + T[:3, 3] for p, T in zip(pts_cam, abs_poses)])
    o, n, u, v = _plane_basis(world)
    d = world - o
    s_all, t_all = (d @ u) * 1000.0, (d @ v) * 1000.0
    lo = (s_all.min(), t_all.min())
    shape = (int((t_all.max() - lo[1]) / cell_mm) + 1, int((s_all.max() - lo[0]) / cell_mm) + 1)
    cells = [_frame_cells(p, T, o, n, u, v, intr, lo, cell_mm, shape) for p, T in zip(pts_cam, abs_poses)]
    s_centers = []
    for c in cells:
        arr = np.array([(val[1], val[2]) for val in c.values()]) if c else np.zeros((1, 2))
        s_centers.append(tuple(arr.mean(axis=0)))
    if return_plane:
        return cells, s_centers, (o, n, u, v)
    return cells, s_centers


def frame_edge_weights(points_cam: np.ndarray, intr) -> np.ndarray:
    """Feathering weight of every point of ONE frame: 1 in the middle of the frame, smoothly down to
    FEATHER_MIN at the frame's edge (edges taken from where its depth actually is). With per-cell
    weighted means, neighbouring frames then cross-fade over ~3 cm instead of switching at a line --
    the switch is what draws a seam wherever two frames disagree by a few tenths of a mm."""
    z = points_cam[:, 2]
    u = intr.fx * points_cam[:, 0] / z + intr.cx
    v = intr.fy * points_cam[:, 1] / z + intr.cy
    u0, u1 = np.percentile(u, [0.5, 99.5])
    v0, v1 = np.percentile(v, [0.5, 99.5])
    d = np.minimum.reduce([u - u0, u1 - u, v - v0, v1 - v])
    x = np.clip(d / FEATHER_PX, 0.0, 1.0)
    w = x * x * (3 - 2 * x)                      # smoothstep
    return np.maximum(w, FEATHER_MIN).astype(np.float32)


def adjust_and_merge(frames_cam: list, abs_poses: list, intr, shared_bowl: bool = False,
                     cell_mm: float = CELL_MM, return_info: bool = False):
    """frames_cam: per-frame clouds in their OWN camera frame (as captured);
    abs_poses: 4x4 world <- frame from the pose graph. Returns the merged,
    seam-corrected cloud in the world (= frame 0) frame.

    shared_bowl=False is the tested setting: the sensor's own pattern is
    removed per pixel by depth_pattern.py before this runs (a quadratic bowl
    here was tried and distorted the wall shape -- see PROJECT_LOG 2026-11-18)."""
    pts_cam = [np.asarray(f.points) for f in frames_cam]
    cells, s_centers, (o, n, u, v) = frame_cells_all(frames_cam, abs_poses, intr, cell_mm, return_plane=True)
    params, bowl, stats = solve_corrections(cells, s_centers, shared_bowl)
    log.info("seam adjust: %d overlap pairs, rms %.3f -> %.3f mm", stats["pairs"], stats["before_rms_mm"], stats["after_rms_mm"])

    merged = o3d.geometry.PointCloud()
    all_pts, all_cols, all_w = [], [], []
    for f, p, T, (a, bb, cc), sc in zip(frames_cam, pts_cam, abs_poses, params, s_centers):
        all_w.append(frame_edge_weights(p, intr))
        pw = p @ T[:3, :3].T + T[:3, 3]
        dd = pw - o
        s, t = (dd @ u) * 1000.0, (dd @ v) * 1000.0
        z = p[:, 2]
        pu = (intr.fx * p[:, 0] / z + intr.cx) / intr.width - 0.5
        pv = (intr.fy * p[:, 1] / z + intr.cy) / intr.height - 0.5
        corr = a + bb * (s - sc[0]) / 100.0 + cc * (t - sc[1]) / 100.0 + bowl[0] * pu * pu + bowl[1] * pu * pv + bowl[2] * pv * pv
        all_pts.append(pw + (corr / 1000.0)[:, None] * n[None, :])
        if f.has_colors():
            all_cols.append(np.asarray(f.colors))
    merged.points = o3d.utility.Vector3dVector(np.vstack(all_pts))
    if len(all_cols) == len(frames_cam):
        merged.colors = o3d.utility.Vector3dVector(np.vstack(all_cols))
    if return_info:
        return merged, dict(stats, params=params, bowl=bowl, weights=np.concatenate(all_w))
    return merged
