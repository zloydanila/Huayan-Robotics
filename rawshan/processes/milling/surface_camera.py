"""Stationary Ferret shots. This module has no arm or motion interface."""
import math
import time

import numpy as np

from rawshan.processes.milling import ucs as U
from rawshan.processes.milling.surface import MAX_Z


class CalibrationError(RuntimeError):
    """Only this failure permits trying local registration on a first frame."""


RING_PX = 25          # кольцо вокруг метки без своей глубины: ~7 мм при 250 мм до камеры
RING_MIN = 200        # столько точек глубины в кольце, и не меньше 1/8 с каждой стороны
RING_FLAT_MM = .6     # 90 % точек кольца ближе к плоскости -- площадка ровная


class Shot:
    def __init__(self, depth, intr, transform, jpeg, *, info="", blocked=""):
        self.info, self.blocked = info, blocked
        self.depth, self.intr, self.jpeg = depth, intr, jpeg
        self.R, self.t = transform[:3, :3], transform[:3, 3]

    def _project(self, u, v, d):
        k = self.intr
        xyz = np.stack(((u-k.cx)*d/k.fx, (v-k.cy)*d/k.fy, d), axis=-1)
        return xyz @ self.R.T + self.t

    def point(self, u, v):
        if self.blocked:
            raise RuntimeError(self.blocked)
        h, w = self.depth.shape
        if not (0 <= u < w and 0 <= v < h):
            raise RuntimeError("Укажите метку в кадре")
        i, j = int(u), int(v)
        patch = self.depth[max(0, j-3):j+4, max(0, i-3):i+4]
        d = patch[patch > 0]
        if len(d) < 12 or np.ptp(np.percentile(d, [10, 90])) > 1.2:
            # Жирная метка маркером гасит ИК-подсветку: под ней дыра в глубине (2026-12-22).
            # На ровной площадке высоту под меткой даёт плоскость по кольцу вокруг неё.
            ring = self._ring_depth(u, v)
            if ring is None:
                raise RuntimeError("У метки нет устойчивой глубины. Нужна точка внутри поверхности, вдали от кромки")
            return self._project(u, v, ring)
        return self._project(u, v, float(np.median(d)))

    def _ring_depth(self, u, v, r=RING_PX):
        """Глубина в (u, v) по плоскости через измеренные точки в радиусе r пикселей.
        Только если точки есть со всех четырёх сторон и плоскость ровная -- без экстраполяции."""
        h, w = self.depth.shape
        j0, j1, i0, i1 = max(0, int(v)-r), min(h, int(v)+r+1), max(0, int(u)-r), min(w, int(u)+r+1)
        vv, uu = np.mgrid[j0:j1, i0:i1]
        du, dv = (uu - u).astype(float), (vv - v).astype(float)
        z = np.asarray(self.depth[j0:j1, i0:i1], float)
        ok = (z > 0) & (du*du + dv*dv <= r*r)
        if ok.sum() < RING_MIN or min((ok & side).sum() for side in (du > 3, du < -3, dv > 3, dv < -3)) < RING_MIN // 8:
            return None
        A = np.column_stack((du[ok], dv[ok], np.ones(int(ok.sum()))))
        coef = np.linalg.lstsq(A, z[ok], rcond=None)[0]
        if np.percentile(np.abs(A @ coef - z[ok]), 90) > RING_FLAT_MM:
            return None
        return float(coef[2])

    def sample(self, xs, ys, offset):
        if self.blocked:
            raise RuntimeError(self.blocked)
        # The unknown tool translation is constant at the locked flange orientation.
        # Point and offset are in the same frame and include the same hand-eye translation.
        v, u = np.nonzero(self.depth > 0)
        x, y, z = (self._project(u, v, self.depth[v, u]) - offset).T
        nx, ny = len(xs), len(ys)
        dx, dy = xs[1]-xs[0], ys[1]-ys[0]
        i, j = np.rint((x-xs[0])/dx).astype(int), np.rint((y-ys[0])/dy).astype(int)
        r = min(2.5, .45*dx, .45*dy)
        dist2 = (x-xs[0]-i*dx)**2 + (y-ys[0]-j*dy)**2
        ok = (i >= 0) & (j >= 0) & (i < nx) & (j < ny) & (dist2 < r*r)
        ids, heights = (j*nx+i)[ok], z[ok]
        order = np.argsort(ids)
        keys, pos, counts = np.unique(ids[order], return_index=True, return_counts=True)
        result = np.full(nx*ny, np.nan)
        for key, start, count in zip(keys, pos, counts):
            if count < 10:
                continue
            idx = order[start:start+count]
            lo, med, hi = np.percentile(heights[idx], [10, 50, 90])
            if abs(med) <= MAX_Z and hi-lo <= 1.2:
                result[key] = med
        return result.reshape(ny, nx)


def transform_for(ucs, pose, calibration):
    if calibration is None:
        raise RuntimeError("Нет калибровки Ferret. Нужны hand_eye.json и color_depth.json")
    t = np.eye(4)
    t[:3, :3] = U.rot(*pose[3:6])
    t[:3, 3] = np.subtract(pose[:3], ucs[:3])
    t[:3] = U.rot(*ucs[3:6]).T @ t[:3]
    he, cd = calibration
    result = t @ he @ cd
    if (result.shape != (4, 4) or not np.isfinite(result).all() or
            not np.allclose(result[:3, :3].T @ result[:3, :3], np.eye(3), atol=1e-4) or
            np.linalg.det(result[:3, :3]) < .999):
        raise RuntimeError("Некорректная матрица калибровки Ferret")
    check_view(result[:3, :3])
    return result


def check_view(rotation):
    angle = math.degrees(math.acos(float(np.clip(-rotation[2, 2], -1, 1))))
    if not math.isfinite(angle) or angle > 35:
        raise RuntimeError(f"По привязке Ferret угол к нормали {angle:.1f}° (предел 35°). "
                           "Проверьте направление камеры и UCS или выберите «По 3 меткам»")


def local_transform(shot, pixels, corners, origin):
    """Rigid depth -> part registration for one survey with locked flange angles."""
    if len(pixels) != 3 or not all(corners[:3]):
        raise RuntimeError("Нужны три метки UCS в одном кадре")
    src = np.array([shot.point(u, v) for u, v in pixels], float)
    dst = np.array(corners[:3], float)
    if not np.isfinite([src, dst]).all():
        raise RuntimeError("Некорректные координаты меток")
    for a, b in ((0, 1), (0, 2), (1, 2)):
        gap = abs(math.dist(src[a], src[b]) - math.dist(dst[a], dst[b]))
        if gap > 1.0:
            raise RuntimeError(f"Расстояние между метками {a+1} и {b+1} расходится с UCS на {gap:.2f} мм "
                               "(предел 1 мм). Проверьте порядок и центры меток")
    u, spread, vt = np.linalg.svd((src-src.mean(0)).T @ (dst-dst.mean(0)))
    if spread[1] < 225:
        raise RuntimeError("Метки слишком близко или на одной прямой. Разнесите их по углам")
    rot = vt.T @ np.diag([1., 1., np.linalg.det(vt.T @ u.T)]) @ u.T
    check_view(rot)
    shift = dst.mean(0) - rot @ src.mean(0)
    error = np.max(np.linalg.norm(src @ rot.T + shift - dst, axis=1))
    if error > .5:
        raise RuntimeError(f"Невязка меток {error:.2f} мм превышает 0,5 мм")
    # At unchanged orientation the translation of the lens equals that of the flange.
    return rot, shift - np.asarray(origin), float(error)


def registered(shot, registration, origin):
    rot, offset, _ = registration
    check_view(rot)
    transform = np.eye(4)
    transform[:3, :3] = rot
    transform[:3, 3] = offset + np.asarray(origin)
    return Shot(shot.depth, shot.intr, transform, shot.jpeg, info=shot.info, blocked=shot.blocked)


def average(cam, cancel, frames=24, warmup=3.0, *, stats=None):
    """Accumulate independent streams while the arm is stationary. Never invent depth."""
    start = time.monotonic()
    count = total = squares = ir = None
    n = ni = 0
    while n < frames or ni < frames:
        if cancel.is_set():
            raise RuntimeError("Съёмка отменена")
        if time.monotonic()-start > warmup + 10:
            break
        f = cam.read(timeout_ms=200)
        if f is None or time.monotonic()-start < warmup:
            continue
        if ni < frames and f.ir_gray is not None:
            image = np.asarray(f.ir_gray)
            if ir is None:
                ir = np.zeros_like(image, dtype=float)
            ir += image
            ni += 1
        if n >= frames or f.depth_mm is None:
            continue
        d = np.asarray(f.depth_mm, dtype=float)
        if count is None:
            count, total, squares = [np.zeros_like(d) for _ in range(3)]
        valid = (d > 100) & (d < 700)
        d = np.where(valid, d, 0)
        count += valid
        total += d
        squares += d*d
        n += 1
    if cancel.is_set():
        raise RuntimeError("Съёмка отменена")
    if not ni and not n:
        raise RuntimeError("За 10 с нет кадров ИК и глубины. Закройте другие программы съёмки и проверьте USB")
    if ni and n and ir.shape != count.shape:
        raise RuntimeError("Размеры ИК и глубины различаются. Проверьте профили Ferret")
    depth = np.zeros_like(count if n else ir, dtype=np.float32)
    if n == frames:
        denom = np.maximum(1, count)
        mean = total/denom
        good = (count >= .75*n) & (squares/denom - mean**2 <= 1.0)
        depth[good] = mean[good]
    image = ir/ni if ni else np.zeros_like(depth)
    info = f"ИК {ni}/{frames} · глубина {n}/{frames} · стабильных пикселей {100*np.count_nonzero(depth)/depth.size:.1f}%"
    if ni < frames or not image.any():
        reason = "Нет полноценного ИК-изображения. Проверьте поток Y8"
    elif n < frames:
        reason = "Недостаточно кадров глубины Y16. Проверьте USB и закройте другие программы съёмки"
    elif not depth.any():
        reason = "Нет устойчивой глубины в диапазоне 100–700 мм. Проверьте расстояние и неподвижность"
    else:
        reason = ""
    if stats is not None:
        stats.update(info=info, blocked=reason)
    elif reason:
        raise RuntimeError(f"{reason}. {info}")
    return depth, image


def _preview(depth, ir):
    import cv2
    if not ir.any():
        # A depth-only visualization is diagnostic. It cannot be used to select marks.
        ir = depth
    gray = cv2.normalize(ir, None, 0, 255, cv2.NORM_MINMAX, dtype=cv2.CV_8U)
    preview = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    if depth.any():
        preview[depth <= 0, 2] = 180
    ok, jpeg = cv2.imencode(".jpg", preview)
    if not ok:
        raise RuntimeError("Не удалось собрать превью Ferret")
    return jpeg.tobytes()


import os
import threading

REWARM_S = 0.5      # камера уже открыта (скан): только сбросить кадры, снятые на ходу
# Держать камеру открытой весь скан -- только не на Windows. 2026-12-18: на Windows (WMF UVC) Ferret за минуту
# непрерывного потока отваливалась («setXu failed», «Device is deactivated»), и остановка потока роняла весь
# сервер вместе со связью с рукой. Там -- как раньше: открыть, снять, закрыть на каждый кадр.
# RAWSHAN_FERRET_KEEP=1 / 0 -- принудительно.
KEEP_OPEN = {"1": True, "0": False}.get(os.environ.get("RAWSHAN_FERRET_KEEP", ""), os.name != "nt")
_session = dict(keep=False, ctx=None, cam=None)
_session_lock = threading.Lock()


def session_begin():
    """Скан: камера остаётся открытой между кадрами (открытие + прогрев 3 с -- на первом кадре). На Windows --
    нет (KEEP_OPEN)."""
    with _session_lock:
        _session["keep"] = KEEP_OPEN


def session_end():
    """Закрыть камеру скана (USB свободен для других программ)."""
    with _session_lock:
        _session["keep"] = False
        _close()


def session_open():
    return _session["cam"] is not None


def _close():
    ctx, _session["ctx"], _session["cam"] = _session["ctx"], None, None
    if ctx is not None:
        try:
            ctx.__exit__(None, None, None)
        except Exception:      # noqa: BLE001 -- закрытие не должно ронять скан
            pass


def _open_camera():
    from pyorbbecsdk import OBDepthPrecisionLevel
    from rawshan.hw.camera.ferret_camera import FerretCamera
    try:
        camera = FerretCamera(surface_only=True, enable_imu=False,
                              depth_precision=OBDepthPrecisionLevel.ZERO_POINT_ZERO_FIVE_MM)
        return camera, camera.__enter__()
    except Exception as exc:
        raise RuntimeError(f"Не удалось открыть потоки Ferret (ИК + глубина). {exc}") from exc


def capture(ucs, pose, cancel, *, raw=False):
    from rawshan.hw.camera.depth_pattern import apply_pattern
    transform = np.eye(4)
    if not raw:
        try:
            from rawshan.calib.to_base import calibration
            transform = transform_for(ucs, pose, calibration())
        except (RuntimeError, ValueError, OSError, KeyError, TypeError, ImportError) as exc:
            raise CalibrationError(str(exc)) from exc
    # A native SDK call (including close) can stall the entire interpreter.
    # The child only captures a raw frame. Only the parent knows the arm pose.
    if not raw and os.name == "nt" and not KEEP_OPEN:
        from rawshan.processes.milling.scan_worker import isolated
        return isolated(cancel, transform)
    try:
        import pyorbbecsdk  # noqa: F401
        import rawshan.hw.camera.ferret_camera  # noqa: F401
    except ImportError as e:
        raise RuntimeError(f"Не установлен драйвер камеры или зависимость Ferret ({e})") from e
    stats = {}
    if cancel.is_set():
        raise RuntimeError("Съёмка отменена")
    with _session_lock:
        if _session["keep"]:
            fresh = _session["cam"] is None
            if fresh:
                _session["ctx"], _session["cam"] = _open_camera()
            try:
                depth, ir = average(_session["cam"], cancel, warmup=3.0 if fresh else REWARM_S, stats=stats)
                intr = _session["cam"].intrinsics
            except Exception:
                _close()               # следующий кадр откроет камеру заново
                raise
        else:
            ctx, cam = _open_camera()
            try:
                depth, ir = average(cam, cancel, stats=stats)
                intr = cam.intrinsics
            finally:
                ctx.__exit__(None, None, None)
    depth = apply_pattern(depth)
    return Shot(depth, intr, transform, _preview(depth, ir), **stats)
