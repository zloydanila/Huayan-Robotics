"""Перенос исходных кадров Ferret внутри одной сессии после расширения UCS."""
from copy import copy
from pathlib import Path
import hashlib

import numpy as np

from rawshan.processes.milling import scan_extension, surface_camera


def flat_id(path):
    """Фиксируем содержимое поправки глубины. Отсутствие файла тоже состояние."""
    try:
        return hashlib.sha256(Path(path).read_bytes()).digest()
    except FileNotFoundError:
        return None
    except OSError as exc:
        raise RuntimeError("Не удалось проверить поправку глубины Ferret") from exc


def reproject(shot, pose, calibration, old_frame, new_frame):
    """Пересчитать depth → UCS через базу, без поворота картинки и интерполяции старой карты."""
    if len(pose) != 6 or not np.isfinite(pose).all():
        raise RuntimeError("Некорректная поза исходного кадра")
    original = surface_camera.transform_for(old_frame, pose, calibration)
    if not (np.allclose(original[:3, :3], shot.R, atol=1e-7, rtol=0) and
            np.allclose(original[:3, 3], shot.t, atol=1e-5, rtol=0)):
        raise RuntimeError("Привязка исходного кадра не совпадает с позой фланца")
    k = shot.intr
    if (shot.depth.shape != (k.height, k.width) or not np.isfinite([k.fx, k.fy, k.cx, k.cy]).all()
            or min(k.fx, k.fy) <= 0):
        raise RuntimeError("Проверьте параметры кадра Ferret")
    transform = surface_camera.transform_for(new_frame, pose, calibration)
    return surface_camera.Shot(shot.depth, k, transform, shot.jpeg, info=shot.info, blocked=shot.blocked)


def rebuild(blank, source, pose, cancel):
    """Фоновый расчёт на частной копии. Рабочая карта не меняется до публикации."""
    if (source.views < 2 or source.views != len(source.poses) or source.views != len(source.H)
            or source.return_pose is None or source.start_pose is None or source._verify_block
            or source.digest != blank.digest or not np.array_equal(source.tip, blank.tip)
            or not np.array_equal(source.cut_rpy, blank.cut_rpy) or source.flat_id != blank.flat_id):
        raise RuntimeError("Нет цельной серии Ferret с прежней привязкой")
    s = copy(blank)
    s.shots, s.poses, s.H, s._wide = [], [], [], []
    s.quality = dict(blank.quality)
    s.reuse = None
    s.camera_calibration = source.camera_calibration
    s.reuse_dock = list(source.return_pose)
    s.return_pose = list(pose)
    original = []
    # Источники остаются на диске в прежней UCS. Абсолютные пути не идут в snapshot.
    retained = getattr(source, "trace_reuse", ())
    audit = []
    for i, (shot, at) in enumerate(zip(source.shots, source.poses)):
        if cancel.is_set():
            raise RuntimeError("Пересчёт отменён")
        if i in source._retaken or shot.blocked:
            continue
        frame = reproject(shot, at, s.camera_calibration, source.ucs, s.ucs)
        s.project_shot(frame, at)
        original.append(i)
        folder, index = retained[i][:2] if i < len(retained) else (source.folder, i)
        transform = np.eye(4)
        transform[:3, :3], transform[:3, 3] = frame.R, frame.t
        audit.append((folder, index, transform.tolist()))
    if s.views < 2 or cancel.is_set():
        raise RuntimeError("Недостаточно исходных кадров для переноса")
    s.reuse = dict(frames=s.views, added=0, reason="", source=source.quality.get("scan_id"),
                   original=original, clearance=source.reuse_clearance)
    s.trace_reuse = tuple(audit)
    s.solve()
    return s


def plan(s):
    """Доснять пропуски в полосе и ненадёжные опоры под резом после смены плоскости."""
    need = s.holes | s.conflicts | (s.cut_support & (s.observations < 2))
    if not need.any():
        return
    q = s.quality
    # Для пустого узла нужны два наблюдения, для слабого — одно.
    demand = int(need.sum() + np.count_nonzero(need & (s.observations == 0)))
    if s.previous_weak is not None and demand >= s.previous_weak:
        raise RuntimeError("Досъёмка не улучшила покрытие. Проверьте угол и крепление камеры")
    q["demand"] = demand
    if s.extra_rounds >= scan_extension.MAX_ROUNDS:
        raise RuntimeError("После двух досъёмок остались слабые опоры. Проверьте привязку камеры")
    mask = np.where(s.observations == 0, "0", np.where(need | (s.observations < 2), "4", "1"))
    try:
        extra = scan_extension.centers(s, np.asarray(s.x), np.asarray(s.y), mask, need,
                                       np.asarray(s.corners)[:, :2])
    except ValueError as exc:
        raise RuntimeError(str(exc)) from exc
    q.update(extra=extra, can_rescan=True)
    raise RuntimeError(f"После пересчёта нужно уточнить {int(need.sum())} узлов. "
                       f"К досъёмке запланировано кадров — {len(extra)}")


def transfer(a, b, clearance):
    """Сначала строго по Z, затем XY на высоте, в конце только вертикальный спуск."""
    top = max(a[2], b[2], clearance)
    stops = []
    if top - a[2] > .001:
        stops.append(("lift", [*a[:2], top]))
    if np.linalg.norm(np.subtract(a[:2], b[:2])) > .001:
        stops.append(("across", [*b[:2], top]))
    if top - b[2] > .001:
        stops.append(("lower", list(b)))
    return stops
