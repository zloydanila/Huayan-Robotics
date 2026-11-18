"""Where does the camera look, relative to the robot's base axes? Measured
from an ordinary grid scan -- no target, no rigid mount needed.

Inside a scan neighbouring frames overlap by ~half. For every such pair:
  * the robot says how far the TCP moved, in BASE coordinates: d = p_j - p_i;
  * the wall says where camera j really is in camera i's frame: t = the
    translation of the wall-based join (patch_merge.register_patches, relief +
    texture correlation + depth fit) of frame j onto frame i.
The tool orientation is the same for all frames of a scan, so t = R d with
R = the rotation base -> camera. R is solved over all pairs (Procrustes /
Kabsch). The pairs span the wall plane (two directions), which fixes the
whole rotation.

What it's for: the old seed formula assumed the camera axes are the base axes
up to signs ("x_cam = -X_base, z_cam = -Y_base ..."). A camera a few degrees
off that (it's on a ball head and set square to the WALL, not to the robot)
turns a 10 cm move along the wall into ~8 mm of depth -- the error seen when
two scans were placed by poses (PROJECT_LOG 2026-11-18). With R the poses
place a neighbouring scan correctly in depth as well.
"""
import json
import os

import numpy as np

AXES_FILE = "camera_axes.json"


def formula_rotation(x_axis: int, y_axis: int, dist_axis: int, dist_sign: int) -> np.ndarray:
    """The rotation implied by the old seed formula t = (-dx, -dy, -dist_sign * dd)."""
    R = np.zeros((3, 3))
    R[0, x_axis] = -1.0
    R[1, y_axis] = -1.0
    R[2, dist_axis] = -float(dist_sign)
    return R


def procrustes(d: np.ndarray, t: np.ndarray, w: np.ndarray = None) -> np.ndarray:
    """Rotation R minimizing sum w |t - R d|^2 (Kabsch, proper rotation)."""
    w = np.ones(len(d)) if w is None else w
    H = (d * w[:, None]).T @ t
    U, _, Vt = np.linalg.svd(H)
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    return Vt.T @ D @ U.T


def _neighbour_pairs(metas):
    """Physically adjacent frames. meta["col"] is the column in SCAN order -- the serpentine runs every
    odd row backwards, so the physical column there is cols-1-col."""
    cols = max(m["col"] for m in metas) + 1
    pos = {(m["row"], m["col"] if m["row"] % 2 == 0 else cols - 1 - m["col"]): i for i, m in enumerate(metas)}
    pairs = []
    for (r, c), i in pos.items():
        for dr, dc in ((0, 1), (1, 0)):
            j = pos.get((r + dr, c + dc))
            if j is not None:
                pairs.append((i, j))
    return pairs


def estimate_from_frames(clouds, poses_mm, metas, x_axis, y_axis, dist_axis, dist_sign, min_score=0.3):
    """clouds: per-frame clouds in their own camera frame; poses_mm: TCP poses; metas: dicts with row/col.
    Returns dict(R, angle_vs_formula_deg, pairs_used, resid_mm, coupling ...) or None."""
    from patch_merge import register_patches
    R0 = formula_rotation(x_axis, y_axis, dist_axis, dist_sign)
    ds, ts, ws = [], [], []
    for i, j in _neighbour_pairs(metas):
        d = np.subtract(poses_mm[j][:3], poses_mm[i][:3])
        init = np.eye(4)
        init[:3, 3] = R0 @ d / 1000.0
        try:
            # relief only: the colour texture is mapped onto the depth ~11% short horizontally (colour and
            # depth are different sensors), which pulls texture-based joins off -- measured 2026-11-18
            T, info = register_patches(clouds[i], clouds[j], init, search_mm=40.0, rot_deg=2.0, voxel_m=0.002,
                                       use_texture=False)
        except Exception:
            continue
        if info.get("score", 0) < min_score or "overlap_rms_mm" not in info:
            continue
        # displacement of the WALL PATCH frame j sees (its centroid), not of the camera origin: the
        # origin sits 26 cm off the wall, so a 0.5 deg tilt of the join alone would move it by 2+ mm
        c = np.asarray(clouds[j].points).mean(axis=0)
        ds.append(d)
        ts.append((T[:3, :3] @ c + T[:3, 3] - c) * 1000.0)
        ws.append(info["score"])
    if len(ds) < 3:
        return None
    d, t, w = np.array(ds), np.array(ts), np.array(ws)
    R = procrustes(d, t, w)
    for _ in range(2):  # drop gross outliers (a bad join), refit
        r = np.linalg.norm(t - d @ R.T, axis=1)
        keep = r < max(3.0, 3 * np.median(r))
        if keep.sum() >= 3 and not keep.all():
            d, t, w = d[keep], t[keep], w[keep]
            R = procrustes(d, t, w)
    resid = np.linalg.norm(t - d @ R.T, axis=1)
    resid0 = np.linalg.norm(t - d @ R0.T, axis=1)
    ang = np.degrees(np.arccos(np.clip((np.trace(R0.T @ R) - 1) / 2, -1, 1)))
    # depth (camera z) per mm of TCP motion along each base axis -- the coupling that broke pose placement
    return dict(R=R.tolist(), angle_vs_formula_deg=round(float(ang), 2), pairs_used=int(len(d)),
                resid_mm=round(float(np.median(resid)), 2), resid_formula_mm=round(float(np.median(resid0)), 2),
                depth_per_mm=[round(float(v), 4) for v in R[2]])


def estimate_for_run(run_dir: str, use_pattern: bool = True):
    """From a saved scan folder (shot_NN/depth_mm.npy + meta.json); caches camera_axes.json there."""
    import sys
    tests = os.path.join(os.path.dirname(os.path.abspath(__file__)), "tests")
    if tests not in sys.path:
        sys.path.insert(0, tests)
    import offline_restitch_grid as R_  # noqa: E402  (frame processing identical to the live scan)
    plan = json.load(open(os.path.join(run_dir, "scan_plan.json"), encoding="utf-8"))
    p, cal = plan["plan"], plan["calibration"]
    ff = None
    if use_pattern:
        from depth_pattern import load_pattern_image
        ff = load_pattern_image()
    clouds, poses, metas = [], [], []
    for k in range(1, p["cols"] * p["rows"] + 1):
        sd = os.path.join(run_dir, f"shot_{k:02d}")
        meta = json.load(open(os.path.join(sd, "meta.json")))
        pcd, _, pose, _, _ = R_.load_shot(sd, tuple(meta["pose"]), flatfield=ff)
        clouds.append(pcd); poses.append(pose); metas.append(meta)
    out = estimate_from_frames(clouds, poses, metas, p["x_axis"], p["y_axis"],
                               cal["distance"]["axis"], cal["distance"]["sign"])
    if out is not None:
        out["orientation_rpy"] = [round(float(v), 2) for v in poses[0][3:6]]
        with open(os.path.join(run_dir, AXES_FILE), "w", encoding="utf-8") as f:
            json.dump(out, f, indent=2)
    return out


def load_for_run(run_dir: str):
    path = os.path.join(run_dir, AXES_FILE)
    if os.path.isfile(path):
        with open(path, encoding="utf-8") as f:
            return json.load(f)
    return None
