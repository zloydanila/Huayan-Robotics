"""Плоскость детали по одному снимку Ferret: повернуть фрезу перпендикулярно и задать наклон UCS без касаний.

Только расчёт, движения нет. Высоту и место рисунка снимок не задаёт -- это касания.
"""
import math

import numpy as np

from rawshan.processes.milling import scan_map as SM, ucs as U

DIST = (210., 300.)        # расстояние камера -- деталь, мм: ближе и дальше глубина Ferret хуже
TOL_MM = .6                # точка на плоскости
MIN_SHARE = .7             # столько точек кадра должно лежать на одной плоскости (остальное -- фон, крепёж)
MIN_POINTS = 40000         # измеренных пикселей в рабочей части кадра
MIN_SPAN = 90.             # деталь в кадре не меньше, мм, в обе стороны
MAX_RMS = .35              # ровность, мм
MAX_TURN_DEG = 10.         # поворот больше -- не доводка, а неверная поза или привязка
MIN_CLEAR = 50.            # запас фрезы и камеры над деталью за весь поворот, мм


class LevelError(RuntimeError):
    pass


def rodrigues(w):
    w = np.asarray(w, float)
    a = float(np.linalg.norm(w))
    if a < 1e-12:
        return np.eye(3)
    k = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]]) / a
    return np.eye(3) + math.sin(a) * k + (1 - math.cos(a)) * (k @ k)


def tilt_vector(slopes, ucs, rpy):
    """Наклон карты по сдвигам кадров (scan_map.frame_tilt) -> поворот-поправка в осях фланца, рад.
    Ошибка привязки камеры стоит на фланце, поэтому годится для любой позы руки."""
    sx, sy = slopes
    return U.rot(*rpy).T @ U.rot(*ucs[3:6]) @ np.array([-sy, sx, 0.])


def plane(points, seed=0):
    """Плоскость большинства точек (N, 3): нормаль, точка, доля, rms. Край листа и фон не тянут её."""
    p = np.asarray(points, float)
    rng = np.random.default_rng(seed)
    best, take = None, 0
    probe = p[rng.choice(len(p), min(4000, len(p)), replace=False)]
    for _ in range(200):
        a, b, c = probe[rng.choice(len(probe), 3, replace=False)]
        n = np.cross(b - a, c - a)
        size = np.linalg.norm(n)
        if size < 200.:                                   # почти на одной прямой или рядом
            continue
        k = int((np.abs((probe - a) @ (n / size)) < TOL_MM).sum())
        if k > take:
            best, take = (n / size, a), k
    if best is None:
        raise LevelError("В кадре не видно плоской поверхности")
    n, a = best
    for _ in range(4):
        on = np.abs((p - a) @ n) < TOL_MM
        a = p[on].mean(axis=0)
        n = np.linalg.svd(p[on] - a, full_matrices=False)[2][2] if on.sum() < 20000 else \
            np.linalg.eigh(np.cov((p[on] - a).T))[1][:, 0]
    on = np.abs((p - a) @ n) < TOL_MM
    return n, a, float(on.mean()), float(np.sqrt(np.mean(((p[on] - a) @ n) ** 2))), on


def measure(shot, rpy, w=None):
    """Снимок (transform -- в осях базы) -> dict(normal, point, distance, share, rms). normal -- от детали к камере."""
    if shot.blocked:
        raise LevelError(shot.blocked)
    depth = SM.trim_edges(SM.corrected_depth(shot))
    v, u = np.nonzero(depth > 0)
    if len(u) < MIN_POINTS * depth.size / (800 * 1280):
        raise LevelError("Мало точек глубины. Поставьте камеру в 220–280 мм от детали, без бликов")
    distance = float(np.median(depth[v, u]))
    if not DIST[0] <= distance <= DIST[1]:
        raise LevelError(f"До детали {distance:.0f} мм. Нужно 220–280 мм")
    pick = np.random.default_rng(1).choice(len(u), min(len(u), 60000), replace=False)
    p = shot._project(u[pick], v[pick], depth[v[pick], u[pick]])
    n, a, share, rms, on = plane(p)
    if share < MIN_SHARE:
        raise LevelError(f"На одной плоскости только {100 * share:.0f} % кадра (нужно {100 * MIN_SHARE:.0f} %). "
                         "Наведите камеру на середину детали, подальше от края и крепежа")
    side = np.linalg.svd(np.column_stack([n, np.zeros((3, 2))]))[0][:, 1:]
    span = np.ptp(np.percentile((p[on] - a) @ side, [2, 98], axis=0), axis=0)
    if span.min() < MIN_SPAN:
        raise LevelError(f"Деталь занимает в кадре {span.min():.0f} мм, нужно от {MIN_SPAN:.0f}")
    if rms > MAX_RMS:
        raise LevelError(f"Поверхность неровная: разброс {rms:.2f} мм (до {MAX_RMS:g}). Выровнять по ней нельзя")
    if float(n @ (np.asarray(shot.t, float) - a)) < 0:
        n = -n
    if w is not None:
        n = rodrigues(U.rot(*rpy) @ np.asarray(w, float)) @ n
    return dict(normal=n / np.linalg.norm(n), point=a, distance=distance, share=share, rms=rms)


def turn_to(rpy, cutter, normal):
    """Кратчайший поворот фланца, после которого фреза смотрит против normal -> (углы фланца, градусы)."""
    d, goal = np.asarray(cutter, float), -np.asarray(normal, float)
    axis = np.cross(d, goal)
    size = float(np.linalg.norm(axis))
    angle = math.atan2(size, float(d @ goal))
    rot = rodrigues(axis / size * angle) if size > 1e-12 else np.eye(3)
    return U.rpy(rot @ U.rot(*rpy)), math.degrees(angle)


def clearance(position, rpy0, rpy1, normal, point, arms):
    """Наименьшая высота точек оснастки arms (оси фланца, мм) над плоскостью за поворот на месте."""
    r0, r1 = U.rot(*rpy0), U.rot(*rpy1)
    delta = r1 @ r0.T
    angle = math.acos(float(np.clip((np.trace(delta) - 1) / 2, -1, 1)))
    axis = np.array([delta[2, 1] - delta[1, 2], delta[0, 2] - delta[2, 0], delta[1, 0] - delta[0, 1]])
    size = np.linalg.norm(axis)
    axis = axis / size if size > 1e-12 else np.zeros(3)
    low = math.inf
    for f in np.linspace(0, 1, 11):
        q = np.asarray(arms, float) @ (rodrigues(axis * angle * f) @ r0).T + np.asarray(position, float)
        low = min(low, float(((q - point) @ normal).min()))
    return low
