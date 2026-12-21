"""Table-mounted ChArUco. Geometry and validation only, no controller or writes."""
import math
from pathlib import Path

import cv2
import numpy as np

from rawshan.calib import collect as C, color_depth as D, solve as S
from rawshan.hw.camera.depth_pattern import apply_pattern

COUNT = 20
CONTROL = (4, 8, 12, 16)  # one-based, alternate quadrants, never fitted
CENTER = D.board_outline_mm().mean(axis=0)
MAX_MM, MAX_DEG = 1., .30


def center(t):
    return t[:3, :3] @ CENTER + t[:3, 3]


def matrix(t):
    m = np.asarray(t, float)
    if (m.shape != (4, 4) or not np.isfinite(m).all() or
            not np.allclose(m[3], [0, 0, 0, 1]) or
            not np.allclose(m[:3, :3].T @ m[:3, :3], np.eye(3), atol=1e-5) or
            abs(np.linalg.det(m[:3, :3])-1) > 1e-5):
        raise ValueError("Некорректная матрица камеры или доски")
    return m


def check_view(obs, *, first=False):
    c = matrix(obs["T_cam_board"])
    x, y, z = center(c)
    if (not np.isfinite([obs["err_px"], obs["share"]]).all() or obs["corners"] < C.MIN_CORNERS
            or not 0 <= obs["err_px"] <= C.MAX_ERR_PX or not .5 <= obs["share"] <= 1):
        raise ValueError("Нужны ≥40 углов, ошибка ≤0,6 px и глубина хотя бы на половине доски")
    if first and (not 245 <= z <= 280 or math.hypot(x, y) > 20 or abs(c[2, 2]) < math.cos(math.radians(8))):
        raise ValueError(f"Направьте камеру по центру перпендикулярно доске с 245–280 мм. "
                         f"Сейчас до центра по Z {z:.0f} мм, от оси {math.hypot(x, y):.0f} мм")
    if not 215 <= z <= 305 or math.hypot(x, y) > 40:
        raise ValueError("Доска ушла от центра или за пределы диапазона глубины")
    return c


def targets(home, he, obs):
    """Return flange transforms. Orbit around the BOARD centre, not a corner or the TCP."""
    he = matrix(he)
    c = check_view(obs, first=True)
    world = home @ he @ c
    normal, _ = D.plane_from_pose(c)
    if (home @ he)[2, :3] @ normal < math.cos(math.radians(6)):
        raise ValueError("Доска или привязка отклонена от горизонтали больше чем на 6°. "
                         "Проверьте стол и крепление. При смене крепления нужна ручная привязка")
    # Closest front-facing attitude, preserving the rotation of the printed pattern.
    front = c[:3, :3].copy()
    axis = np.cross(normal, [0., 0., -1.])
    size = np.linalg.norm(axis)
    if size > 1e-9:
        front = cv2.Rodrigues(axis * (math.asin(size) / size))[0] @ front
    plan = [home]
    for i in range(18):
        phi = i * math.pi/8
        tilt = 22 if i < 16 else (12 if i == 16 else 6)
        roll = -5 * math.sin(2*phi) if i < 16 else 0.
        spin = C.rpy_to_R(0, 0, roll)
        R = cv2.Rodrigues(np.radians(tilt)*np.array([-math.sin(phi), math.cos(phi), 0.]))[0]
        view = np.eye(4)
        view[:3, :3] = R @ spin @ front
        # Slightly deeper on the far side, keeping the centre within Ferret range.
        view[:3, 3] = [0., 0., min(275., center(c)[2])] - view[:3, :3] @ CENTER
        flange = world @ S.inv(view) @ S.inv(he)
        dz = max(0., home[2, 3] - 16. - flange[2, 3])
        view[2, 3] += min(dz / max(.8, -(flange @ he)[2, 2]), 290.-center(view)[2])
        plan.append(world @ S.inv(view) @ S.inv(he))
    plan.append(home.copy())
    return plan


def compare(before, current, *, start=False):
    mm = float(np.linalg.norm(center(before)-center(current)))
    deg = S.angle_deg(before[:3, :3], current[:3, :3])
    if mm > (1. if start else 10.) or deg > (.3 if start else 3.):
        raise ValueError(f"Доска сместилась или изменилась привязка. Центр расходится на "
                         f"{mm:.2f} мм, угол на {deg:.2f}°. Проверьте крепление и доску")


def plane_error(board, transform, intr, depth):
    mask = D.board_mask(board, transform, intr, depth.shape, .7)
    cloud = D.depth_points(depth, intr, mask)
    if len(cloud) < D.MIN_PIXELS or len(cloud) < .5 * np.count_nonzero(mask):
        raise ValueError("Недостаточно точек глубины внутри доски")
    normal, dist, noise = D.fit_plane(cloud)
    predicted = transform @ board
    truth, _ = D.plane_from_pose(predicted)
    mm = abs(float(normal @ center(predicted)-dist))
    deg = math.degrees(math.acos(np.clip(truth @ normal, -1, 1)))
    if not np.isfinite([mm, deg, noise]).all():
        raise ValueError("Не удалось проверить плоскость глубины")
    return dict(depth_mm=mm, depth_deg=deg, noise_mm=noise)


def preflight(folder, number, board, color_depth, intr):
    depth = apply_pattern(np.load(folder/f"pose_{number:02d}_depth.npy", allow_pickle=False))
    error = plane_error(board, S.inv(matrix(color_depth)), intr, depth)
    mm, deg = error["depth_mm"], error["depth_deg"]
    if mm > 5 or deg > 3 or error["noise_mm"] > 1:
        raise ValueError(f"Проверьте размер клеток, плоскость и старую привязку. "
                         f"Глубина и цвет расходятся на {mm:.2f} мм и {deg:.2f}°, "
                         f"разброс {error['noise_mm']:.2f} мм. Нужна проверка вручную")
    return error


def evaluate(run, depths):
    """Fit 16 observations, then independently check all four reserved views in both sensors."""
    poses = run["poses"]
    if len(poses) != COUNT or len(depths) != COUNT:
        raise ValueError("Не хватает снимков для проверки")
    for i, obs in enumerate(poses):
        check_view(obs, first=i == 0)
    x, res, ids = C.solve_run(run, CONTROL)
    X = matrix(x)
    train = [poses[i-1] for i in ids]
    boards = [matrix(p["T_cam_board"]) for p in train]
    flanges = [C.pose_to_T(p["flange"]) for p in train]
    cov = C.tilt_coverage(boards)
    if min(cov.values()) < C.TILT_NEED or C.rotation_spread_deg(flanges)[1] < 10.:
        raise ValueError(f"Недостаточно разных наклонов доски. Счётчики {cov}")
    intr = run["depth_intrinsics"]
    t, dres = D.solve_from_images(boards, [depths[i-1] for i in ids], intr)
    T = matrix(t)
    if dres["n_used"] != len(train):
        raise ValueError("Часть наклонов не дала плоскости глубины")
    control = []
    ref = res["board_in_base"]
    for n in CONTROL:
        p = poses[n-1]
        B = matrix(p["T_cam_board"])
        got = C.pose_to_T(p["flange"]) @ X @ B
        control.append(dict(index=n, mm=float(np.linalg.norm(center(got)-center(ref))),
                            deg=S.angle_deg(got[:3, :3], ref[:3, :3]),
                            **plane_error(B, T, intr, depths[n-1])))
    if not np.isfinite([[v for v in row.values()] for row in control]).all():
        raise ValueError("Контрольные измерения содержат некорректные числа")
    metrics = {k: max(row[k] for row in control) for k in control[0] if k != "index"}
    ok = (all(r["mean_mm"] < MAX_MM and r["mean_deg"] < MAX_DEG for r in [res, dres]) and
          max(metrics["mm"], metrics["depth_mm"]) < MAX_MM and
          max(metrics["deg"], metrics["depth_deg"]) < MAX_DEG and metrics["noise_mm"] < .5)
    report = dict(passed=bool(ok), control=control, peak=metrics, train_mm=res["mean_mm"],
                  train_deg=res["mean_deg"], depth_mm=dres["mean_mm"], depth_deg=dres["mean_deg"],
                  coverage=cov, trained=len(ids))
    if not np.isfinite([report[k] for k in ("train_mm", "train_deg", "depth_mm", "depth_deg")]).all():
        raise ValueError("Некорректные ошибки расчёта")
    return report, (X, res, len(ids), T, dres)


def solve_folder(folder, run):
    import json
    root = Path(folder)
    (root/"poses.json").write_text(json.dumps(run, allow_nan=False), encoding="utf-8")
    depths = [apply_pattern(np.load(root/f"pose_{i:02d}_depth.npy", allow_pickle=False))
              for i in range(1, COUNT+1)]
    result = evaluate(run, depths)
    (root/"validation.json").write_text(json.dumps(result[0], allow_nan=False, indent=2), encoding="utf-8")
    return result
