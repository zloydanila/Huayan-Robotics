"""Joining two wall scans ("patches") by the wall itself -- for walls larger
than the arm's reach, where the robot is moved between patches and its poses
no longer relate one patch to the other.

Each patch is a stitched cloud in its own frame. The wall is (nearly) a plane,
so the 6-DOF problem splits:
  1. planes: rotate/shift B so its best-fit plane coincides with A's
     (fixes the normal, the depth offset and two of the three rotations);
  2. in the plane: rotation about the normal + 2D shift, found by masked
     normalized cross-correlation of 2D maps of both patches over a grid of
     angles -- the maps are the high-passed relief (bumps / dips) and the
     high-passed colour texture; only the cells both patches cover count;
  3. depth: offset + tilt of B fitted on the overlap heights (as seam_adjust).

`init` (B -> A, 4x4) is the rough placement the operator / planner knows
("the next patch is ~35 cm to the right"); the search covers +-search_mm and
+-rot_deg around it.
"""
import numpy as np
import open3d as o3d

CELL_MM = 2.0
HIGHPASS_MM = 25.0      # relief/texture features smaller than this survive; plane tilt and bowls don't
MIN_OVERLAP_CELLS = 1500
# Weight of "no extra tilt beyond the plane alignment". Tested 2026-11-18 (0.01 .. 1000): ANY weight made the
# depth error worse (0.4 -> 0.6..2.1 mm) -- best-fit planes of neighbouring patches of an uneven wall differ by
# several mm/m, so the overlap strip is the only trustworthy tilt source. Kept at 0 (= overlap only).
TILT_PRIOR = 0.0


# --- geometry helpers -----------------------------------------------------------

def plane_frame(points_m: np.ndarray):
    """(origin, normal towards the camera, u, v) of the best-fit plane (SVD, robust trim)."""
    rng = np.random.default_rng(0)
    p = points_m[rng.choice(len(points_m), size=min(len(points_m), 300000), replace=False)]
    o = p.mean(axis=0)
    for _ in range(2):
        _, _, vt = np.linalg.svd(p - o, full_matrices=False)
        n = vt[2]
        d = (p - o) @ n
        keep = np.abs(d - np.median(d)) < 3 * np.std(d) + 1e-6
        p = p[keep]
        o = p.mean(axis=0)
    _, _, vt = np.linalg.svd(p - o, full_matrices=False)
    n = vt[2]
    if n[2] > 0:
        n = -n
    u = vt[0]
    v = np.cross(n, u)
    return o, n, u, v


def _rot_between(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Smallest rotation taking unit vector a onto b."""
    a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)
    v = np.cross(a, b)
    c = float(a @ b)
    if np.linalg.norm(v) < 1e-12:
        return np.eye(3)
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + vx + vx @ vx * (1.0 / (1.0 + c))


def _to_T(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def _apply(T, p):
    return p @ T[:3, :3].T + T[:3, 3]


# --- maps -----------------------------------------------------------------------

def _rasterize(uv_mm, values, lo, shape, cell=CELL_MM):
    iu = np.floor((uv_mm[:, 0] - lo[0]) / cell).astype(np.int64)
    iv = np.floor((uv_mm[:, 1] - lo[1]) / cell).astype(np.int64)
    ok = (iu >= 0) & (iu < shape[1]) & (iv >= 0) & (iv < shape[0])
    flat = iv[ok] * shape[1] + iu[ok]
    cnt = np.bincount(flat, minlength=shape[0] * shape[1]).reshape(shape)
    out = []
    for val in values:
        s = np.bincount(flat, weights=val[ok], minlength=shape[0] * shape[1]).reshape(shape)
        out.append(np.where(cnt > 0, s / np.maximum(cnt, 1), np.nan))
    return out, cnt > 0


def _highpass(img, mask, cell=CELL_MM, sigma_mm=HIGHPASS_MM):
    import cv2
    f = np.where(mask, img, 0.0).astype(np.float64)
    s = sigma_mm / cell
    num = cv2.GaussianBlur(f, (0, 0), s)
    den = cv2.GaussianBlur(mask.astype(np.float64), (0, 0), s)
    hp = np.where(den > 0.3, f - num / np.maximum(den, 1e-9), 0.0)
    m = mask & (den > 0.3)
    # normalize to unit std so relief (mm) and texture (grey) can be summed
    sd = hp[m].std() if m.any() else 1.0
    return hp / max(sd, 1e-9), m


def masked_ncc(f, mf, g, mg, min_overlap=MIN_OVERLAP_CELLS):
    """NCC of g shifted against f for every integer shift (Padfield 2012, FFT).
    Returns (ncc map, overlap map); ncc[dy, dx] at index (dy + g.h - 1, dx + g.w - 1)
    means g placed with its (0,0) at f's (dy, dx)."""
    H = f.shape[0] + g.shape[0] - 1
    W = f.shape[1] + g.shape[1] - 1
    shp = (int(2 ** np.ceil(np.log2(H))), int(2 ** np.ceil(np.log2(W))))
    fft, ifft = np.fft.rfft2, np.fft.irfft2
    f = f * mf
    g = g * mg
    gr, mgr = g[::-1, ::-1], mg[::-1, ::-1].astype(np.float64)
    F, F2, MF = fft(f, shp), fft(f * f, shp), fft(mf.astype(np.float64), shp)
    G, G2, MG = fft(gr, shp), fft(gr * gr, shp), fft(mgr, shp)

    def c(a, b):
        return ifft(a * b, shp)[:H, :W]

    ov = np.round(c(MF, MG))
    ov_safe = np.maximum(ov, 1.0)
    fg = c(F, G)
    f_m = c(F, MG)
    g_m = c(MF, G)
    num = fg - f_m * g_m / ov_safe
    den_f = c(F2, MG) - f_m * f_m / ov_safe
    den_g = c(MF, G2) - g_m * g_m / ov_safe
    den = np.sqrt(np.maximum(den_f, 0) * np.maximum(den_g, 0))
    ncc = np.where((ov >= min_overlap) & (den > 1e-9), num / np.maximum(den, 1e-12), -1.0)
    return ncc, ov


def _subpixel(ncc, iy, ix):
    def para(a, b, c):
        d = a - 2 * b + c
        return 0.0 if abs(d) < 1e-12 else 0.5 * (a - c) / d
    dy = para(ncc[iy - 1, ix], ncc[iy, ix], ncc[iy + 1, ix]) if 0 < iy < ncc.shape[0] - 1 else 0.0
    dx = para(ncc[iy, ix - 1], ncc[iy, ix], ncc[iy, ix + 1]) if 0 < ix < ncc.shape[1] - 1 else 0.0
    return iy + dy, ix + dx


# --- main entry -----------------------------------------------------------------

def register_patches(A: o3d.geometry.PointCloud, B: o3d.geometry.PointCloud, init: np.ndarray,
                     search_mm: float = 80.0, rot_deg: float = 3.0, rot_step_deg: float = 0.5,
                     use_relief: bool = True, use_texture: bool = True, voxel_m: float = 0.0015,
                     cell_mm: float = CELL_MM, refine: bool = True):
    """Returns (T B->A (4x4), info dict with score, overlap, peak sharpness, depth fit).
    cell_mm: raster cell of the correlation (4 mm = ~4x faster, for a coarse "where am I" pass);
    refine=False skips the 0.1 deg angle refinement (a later fine pass does it)."""
    cell = float(cell_mm)
    a = A.voxel_down_sample(voxel_m)
    b = B.voxel_down_sample(voxel_m)
    pa, pb = np.asarray(a.points), _apply(init, np.asarray(b.points))
    ca = np.asarray(a.colors).mean(axis=1) if a.has_colors() else np.zeros(len(pa))
    cb = np.asarray(b.colors).mean(axis=1) if b.has_colors() else np.zeros(len(pb))

    # 1. plane of A; plane of (init-placed) B -> rotate/shift B onto A's plane
    o, n, u, v = plane_frame(pa)
    ob, nb, _, _ = plane_frame(pb)
    R0 = _rot_between(nb, n)
    T_plane = _to_T(R0, -R0 @ ob + ob)            # rotate about B's own centroid
    pb1 = _apply(T_plane, pb)
    T_plane[:3, 3] += n * ((o - pb1.mean(axis=0)) @ n)  # ... and put it on A's plane
    pb1 = _apply(T_plane, pb)

    def plane_coords(p):
        d = p - o
        return np.c_[d @ u, d @ v] * 1000.0, (d @ n) * 1000.0

    uva, ha = plane_coords(pa)
    lo = uva.min(axis=0) - search_mm
    hi = uva.max(axis=0) + search_mm
    shape_a = (int((hi[1] - lo[1]) / cell) + 1, int((hi[0] - lo[0]) / cell) + 1)
    (mha, mga), maskA = _rasterize(uva, [ha, ca], lo, shape_a, cell)
    feats_a = []
    if use_relief:
        feats_a.append(_highpass(np.nan_to_num(mha), maskA, cell))
    if use_texture and a.has_colors():
        feats_a.append(_highpass(np.nan_to_num(mga), maskA, cell))

    uvb0, hb = plane_coords(pb1)
    cen = uvb0.mean(axis=0)
    best = None
    coarse = list(np.arange(-rot_deg, rot_deg + 1e-9, rot_step_deg))
    for th in coarse + (["refine"] if refine else []):
        if th == "refine":  # second pass: 0.1 deg steps around the best coarse angle
            for th2 in np.arange(best["th"] - rot_step_deg, best["th"] + rot_step_deg + 1e-9, 0.1):
                best = _try_angle(th2, best, uvb0, cen, hb, cb, b, lo, feats_a, use_relief, use_texture, search_mm, cell)
            break
        best = _try_angle(th, best, uvb0, cen, hb, cb, b, lo, feats_a, use_relief, use_texture, search_mm, cell)
    return _finish(best, o, n, u, v, T_plane, init, b, plane_coords, lo, shape_a, maskA, mha, cell)


def _try_angle(th, best, uvb0, cen, hb, cb, b, lo, feats_a, use_relief, use_texture, search_mm, cell=CELL_MM):
    """Rasterize B rotated by th about the normal, correlate with A; keep it if it beats `best`."""
    if True:
        c_, s_ = np.cos(np.radians(th)), np.sin(np.radians(th))
        uvb = (uvb0 - cen) @ np.array([[c_, s_], [-s_, c_]]) + cen
        lob = uvb.min(axis=0)
        shape_b = (int((uvb[:, 1].max() - lob[1]) / cell) + 1, int((uvb[:, 0].max() - lob[0]) / cell) + 1)
        (mhb, mgb), maskB = _rasterize(uvb, [hb, cb], lob, shape_b, cell)
        feats_b = []
        if use_relief:
            feats_b.append(_highpass(np.nan_to_num(mhb), maskB, cell))
        if use_texture and b.has_colors():
            feats_b.append(_highpass(np.nan_to_num(mgb), maskB, cell))
        score = None
        for (fa, ma), (fb, mb) in zip(feats_a, feats_b):
            ncc, ov = masked_ncc(fa, ma, fb, mb, int(MIN_OVERLAP_CELLS * (CELL_MM / cell) ** 2))
            score = ncc if score is None else score + ncc
        score = score / len(feats_a)
        # only shifts within +-search_mm of the init placement
        exp_y = (lob[1] - lo[1]) / cell + shape_b[0] - 1
        exp_x = (lob[0] - lo[0]) / cell + shape_b[1] - 1
        r = int(search_mm / cell)
        y0, y1 = max(0, int(exp_y) - r), min(score.shape[0], int(exp_y) + r + 1)
        x0, x1 = max(0, int(exp_x) - r), min(score.shape[1], int(exp_x) + r + 1)
        win = score[y0:y1, x0:x1]
        iy, ix = np.unravel_index(np.argmax(win), win.shape)
        val = float(win[iy, ix])
        if best is None or val > best["score"]:
            sy, sx = _subpixel(score, iy + y0, ix + x0)
            # sharpness: best vs best outside +-10 mm
            k = int(10 / cell)
            w2 = win.copy()
            w2[max(0, iy - k):iy + k + 1, max(0, ix - k):ix + k + 1] = -1
            best = dict(score=val, th=float(th), dy=(sy - exp_y) * cell, dx=(sx - exp_x) * cell, cen=cen,
                        second=float(w2.max()), overlap_cells=int(ov[iy + y0, ix + x0]))
    return best


def _finish(best, o, n, u, v, T_plane, init, b, plane_coords, lo, shape_a, maskA, mha, cell=CELL_MM):
    # 2D result -> 3D: rotate about the normal through B's centroid, shift in the plane
    th = np.radians(best["th"])
    Rn = o3d.geometry.get_rotation_matrix_from_axis_angle(n * th)
    cen3 = o + u * best["cen"][0] / 1000.0 + v * best["cen"][1] / 1000.0
    T_inplane = _to_T(Rn, cen3 - Rn @ cen3)
    T_inplane[:3, 3] += (u * best["dx"] + v * best["dy"]) / 1000.0
    T = T_inplane @ T_plane @ init

    # 3. depth offset + tilt from the overlap (B relative to A)
    pb2 = _apply(T, np.asarray(b.points))
    uvb2, hb2 = plane_coords(pb2)
    (mhb2,), maskB2 = _rasterize(uvb2, [hb2], lo, shape_a, cell)
    both = maskA & maskB2
    info = dict(score=round(best["score"], 3), second=round(best["second"], 3), rot_deg=round(best["th"], 2),
                overlap_cm2=round(both.sum() * cell * cell / 100.0))
    if both.sum() >= MIN_OVERLAP_CELLS * (CELL_MM / cell) ** 2:
        iv, iu = np.nonzero(both)
        X = np.c_[np.ones(iu.size), (iu - iu.mean()) * cell / 1000.0, (iv - iv.mean()) * cell / 1000.0]
        d = (mha - mhb2)[both]
        # tilt prior: the plane alignment (step 1) already set B's tilt from its WHOLE area; the overlap
        # strip pins the tilt well along its length and badly across it. A ridge towards 0 extra tilt
        # lets the long direction follow the data and keeps the short one on the plane alignment.
        lam = TILT_PRIOR * np.sqrt(len(d))
        Xr = np.vstack([X, np.diag([0.0, lam, lam])])
        coef, *_ = np.linalg.lstsq(Xr, np.r_[d, 0.0, 0.0, 0.0], rcond=None)
        resid = d - X @ coef
        # move B along n by the offset and tilt it about the overlap centre
        cu = lo[0] + iu.mean() * cell
        cv = lo[1] + iv.mean() * cell
        c3 = o + (u * cu + v * cv) / 1000.0
        # height(B) += a + b*du + c*dv  -> rotate about u/v axes by small angles
        Rt = o3d.geometry.get_rotation_matrix_from_axis_angle(
            v * (-coef[1] / 1000.0) + u * (coef[2] / 1000.0))
        Td = _to_T(Rt, c3 - Rt @ c3)
        Td[:3, 3] += n * coef[0] / 1000.0
        T = Td @ T
        info.update(depth_offset_mm=round(float(coef[0]), 2), tilt_mm_per_m=(round(float(coef[1]), 2), round(float(coef[2]), 2)),
                    overlap_rms_mm=round(float(np.sqrt(np.mean(resid ** 2))), 3))
    return T, info
