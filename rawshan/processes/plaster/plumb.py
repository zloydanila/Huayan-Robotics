"""Wall lean from plumb ("завал стены"), measured with the robot -- no rigid
camera mount / hand-eye calibration needed.

At every capture of a grid scan we know the TCP pose and the camera's
distance to the wall at the frame centre. Moving the camera 1 mm towards the
wall shortens that distance by 1 mm, so
    W = d_centre - dist_sign * tcp[dist_axis]
is the wall's position along the viewing direction from a FIXED origin,
whatever the robot did to hold the distance. Fit W over the shots as a plane
in (along-wall, up) -- the "up" slope is the lean from vertical, in mm per
metre. The camera's tilt on its ball head doesn't matter: it is the same for
every shot (constant offsets cancel in the slope).

Assumes the robot base is level (base Z = true vertical) -- check with a
spirit level on the base. The vertical span of the scan sets the precision:
the standard error is reported, a short scan gives a wide one.
"""
import json
import os

import numpy as np

CENTER_PATCH_PX = 40   # half-size of the centre patch whose median depth is "the" distance


def center_depth_mm(depth_mm: np.ndarray, half: int = CENTER_PATCH_PX):
    h, w = depth_mm.shape
    patch = depth_mm[h // 2 - half:h // 2 + half, w // 2 - half:w // 2 + half]
    v = patch[patch > 0]
    return float(np.median(v)) if v.size > 50 else None


def wall_lean(poses_mm: list, center_dists_mm: list, x_axis: int, x_sign: int, up_axis: int, up_sign: int,
              dist_axis: int, dist_sign: int):
    """Returns dict(lean_mm_per_m, lean_se_mm_per_m, top=..., yaw_mm_per_m, span_up_mm, n) or None.
    lean > 0: the wall is FARTHER from the robot at the top (top leans away)."""
    if up_axis != 2:
        return None  # "up" isn't base Z -- plumb can't be read off the robot
    # true up = +Z of the base, whatever sign the wall calibration gave "up" (a manual
    # calibration can store it as -Z); x_sign only flips the yaw sign
    rows = [(x_sign * p[x_axis], p[2], d - dist_sign * p[dist_axis])
            for p, d in zip(poses_mm, center_dists_mm) if d is not None]
    if len(rows) < 4:
        return None
    a = np.array(rows, dtype=float)
    h, v, w = a[:, 0], a[:, 1], a[:, 2]
    span_up = float(v.max() - v.min())
    if span_up < 50.0:
        return None  # one row (or nearly): no vertical baseline
    A = np.c_[np.ones_like(h), h - h.mean(), v - v.mean()]
    coef, *_ = np.linalg.lstsq(A, w, rcond=None)
    resid = w - A @ coef
    dof = max(1, len(w) - 3)
    sigma2 = float(resid @ resid) / dof
    cov = sigma2 * np.linalg.inv(A.T @ A)
    yaw, lean = coef[1], coef[2]
    # lean measured along the wall's own normal (a robot not square to the wall stretches it a little)
    k = 1.0 / np.sqrt(1.0 + yaw * yaw)
    return dict(lean_mm_per_m=round(float(lean * k * 1000.0), 1),
                lean_se_mm_per_m=round(float(np.sqrt(cov[2, 2]) * k * 1000.0), 1),
                yaw_mm_per_m=round(float(yaw * 1000.0), 1),
                span_up_mm=round(span_up), n=len(w),
                resid_mm=round(float(np.sqrt(sigma2)), 2))


def wall_lean_for_run(run_dir: str):
    """Same, from a saved scan folder (shot_NN/meta.json + depth_mm.npy)."""
    plan = json.load(open(os.path.join(run_dir, "scan_plan.json"), encoding="utf-8"))
    cal, p = plan["calibration"], plan["plan"]
    poses, dists = [], []
    for i in range(1, p["cols"] * p["rows"] + 1):
        sd = os.path.join(run_dir, f"shot_{i:02d}")
        meta = os.path.join(sd, "meta.json")
        if not os.path.exists(meta):
            return None
        poses.append(json.load(open(meta))["pose"])
        dists.append(center_depth_mm(np.load(os.path.join(sd, "depth_mm.npy"))))
    return wall_lean(poses, dists, p["x_axis"], cal["wall_x"]["sign"], p["y_axis"], cal["wall_y"]["sign"],
                     cal["distance"]["axis"], cal["distance"]["sign"])


def describe(lean: dict) -> str:
    """Human text, e.g. 'верх завален от робота на 3.2 мм/м (±0.8)'."""
    v = lean["lean_mm_per_m"]
    side = "от робота" if v > 0 else "на робота"
    return f"верх завален {side} на {abs(v):.1f} мм/м (±{lean['lean_se_mm_per_m']:.1f})"
