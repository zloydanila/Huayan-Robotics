"""Кнопка «Параллельно поверхности»: снимок Ferret -> угол фрезы к детали -> поворот после подтверждения ->
контрольный снимок. Публикует только поток сервиса; отменённый снимок опубликоваться не может."""
import math
import threading
import time
from concurrent.futures import Future

import numpy as np

from rawshan.processes.milling import check, level as L, scan_map as SM, surface_camera, ucs as U

COMMANDS = {"level_measure": set(), "level_turn": {"rev"}}
SETTLE_S = 1.          # после поворота рука качается: контрольный снимок не раньше
FLAT_DEG = .1          # меньше -- поворачивать нечего (повторяемость одного снимка 0,06°)
STILL_MM = .1
SPHERE_MM = 200.       # кончик фрезы не привязан: оснастка считается шаром такого радиуса


def observe(pose, view, w, cancel):
    """view -- оси детали по фрезе (столбцы в базе): снимок берём в них, плоскость возвращаем в базе."""
    frame = [*pose[:3], *U.rpy(view)]
    shot = surface_camera.capture(frame, pose, cancel)
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = view @ shot.R, view @ shot.t + np.asarray(pose[:3], float)
    return L.measure(surface_camera.Shot(shot.depth, shot.intr, t, b"", info=shot.info, blocked=shot.blocked),
                     pose[3:6], w)


class LevelAlign:
    def __init__(self):
        self._rev = time.time_ns() // 1000
        self._pending = self._turn = self._result = None
        self.status = dict(rev=self._rev, phase="idle", busy=False)

    @property
    def busy(self):
        return self._pending is not None or self._turn is not None

    def _publish(self, phase, **more):
        self._rev += 1
        self.status = dict(rev=self._rev, phase=phase, busy=self.busy, **more)

    def cancel(self, reason="Выравнивание отменено"):
        if self.busy:
            if self._pending:
                self._pending[0].set()
            self._pending = self._turn = self._result = None
            self._publish("error", error=reason)

    def reject(self, error):
        self._pending = self._turn = self._result = None
        self._publish("error", error=error)

    def _start(self, m, before=None):
        if (self._pending or m.arm is None or m.job or m.scanning or m.guide or m._check_job or m.stop_requested() or
                (m._capture_thread is not None and m._capture_thread.is_alive())):
            raise RuntimeError("Сначала завершите обход, движение, съёмку или проверку")
        check.require_frame(m.arm)
        if not m.arm.is_motion_done():
            raise RuntimeError("Дождитесь остановки руки")
        pose = tuple(m._read_pose())
        view, cancel, future = m._part_axes(pose)["rot"], threading.Event(), Future()
        w = m.camera_tilt_vector()

        def worker():
            try:
                future.set_result(observe(pose, view, w, cancel))
            except Exception as exc:                        # noqa: BLE001 -- покажет поток сервиса
                future.set_exception(exc)

        m._capture_thread = threading.Thread(target=worker, daemon=True, name="mill-level")
        m._capture_thread.start()
        self._pending = cancel, future, pose, time.monotonic() + 35, w is not None, before
        self._publish("check" if before is not None else "measure", before=before)

    def measure(self, m):
        if self.busy:
            raise RuntimeError("Снимок уже выполняется")
        self._result = None
        m.surface_normal = None
        self._start(m)

    def turn(self, m, rev):
        r = self._result
        if self.busy or r is None or self.status["phase"] != "ready" or type(rev) is not int or rev != self._rev:
            raise RuntimeError("Снимок устарел. Нажмите «Параллельно поверхности» ещё раз")
        if m.job or m.scanning or m.guide or m._check_job or m.stop_requested():
            raise RuntimeError("Сначала завершите движение, обход или проверку")
        pose = m._read_pose()
        if (not m.arm.is_motion_done() or math.dist(pose[:3], r["pose"][:3]) > .5 or
                U.axis_angle_deg(pose, r["pose"]) > .1):
            self._result = None
            raise RuntimeError("Рука сдвинулась после снимка. Снимите заново")
        m.turn_flange(r["target"], f"параллельно поверхности (на {r['deg']:.2f}°)")
        self._turn = dict(target=r["target"], deg=r["deg"], since=None)
        self._result = None
        self._publish("turn", deg=r["deg"])

    def _evaluate(self, m, plane, pose, corrected):
        n = plane["normal"]
        target, deg = L.turn_to(pose[3:6], m._cutter_dir(pose[3:6]), n)
        view = m._part_axes(pose)["rot"]
        off = view.T @ n
        out = dict(deg=round(deg, 2), tilt_x=round(math.degrees(math.atan2(off[0], off[2])), 2),
                   tilt_y=round(math.degrees(math.atan2(off[1], off[2])), 2), distance=round(plane["distance"]),
                   rms=round(plane["rms"], 2), share=round(100 * plane["share"]), corrected=corrected)
        if deg > L.MAX_TURN_DEG:
            raise L.LevelError(f"Фреза отклонена от поверхности на {deg:.1f}° (предел {L.MAX_TURN_DEG:g}°). Поверните "
                               "её ближе на пульте или проверьте ось фрезы и калибровку камеры")
        return n, target, deg, out

    @staticmethod
    def _clear(pose, target, n, point):
        tip, cal = SM.tip_flange(), None
        try:
            from rawshan.calib.to_base import calibration
            cal = calibration()
        except (ImportError, OSError, RuntimeError, ValueError, KeyError):
            pass
        arms = [[0., 0., 0.]]
        if cal is not None:
            arms.append((np.asarray(cal[0], float) @ np.asarray(cal[1], float))[:3, 3])
        if tip is None:
            return min(L.clearance(pose[:3], pose[3:6], target, n, point, arms),
                       float((np.asarray(pose[:3], float) - point) @ n) - SPHERE_MM)
        return L.clearance(pose[:3], pose[3:6], target, n, point, [*arms, tip])

    def poll(self, m):
        try:
            if self._turn is not None and self._pending is None:
                self._after_turn(m)
                return
            cancel, future, pose, deadline, corrected, before = self._pending
            if time.monotonic() > deadline or m.stop_requested():
                raise RuntimeError("Съёмка остановлена или Ferret не ответила вовремя")
            if (m.arm is None or m.pose is None or not m.arm.is_motion_done() or
                    math.dist(m.pose[:3], pose[:3]) > STILL_MM):
                raise RuntimeError("Рука сместилась во время снимка. Подождите 10 секунд и повторите")
            check.require_orientation(m.pose, pose[3:6])
            if not future.done():
                return
            plane = future.result()
            n, target, deg, out = self._evaluate(m, plane, pose, corrected)
            clear = self._clear(pose, target, n, plane["point"])
            self._pending = self._turn = None
            m.surface_normal = dict(normal=[round(float(v), 7) for v in n], corrected=corrected)
            if before is not None or deg < FLAT_DEG:
                self._publish("done", before=before, **out)
                m.msg(f"Фреза к поверхности под {deg:.2f}°" + (f" (было {before:.2f}°)" if before else ""))
                return
            if clear < L.MIN_CLEAR:
                raise L.LevelError(f"При повороте оснастка окажется в {clear:.0f} мм от детали, нужно от "
                                   f"{L.MIN_CLEAR:.0f}. Поднимите руку")
            self._result = dict(target=target, deg=deg, pose=pose)
            self._publish("ready", **out)
        except Exception as exc:                            # noqa: BLE001 -- причина уходит на страницу
            if self._pending:
                self._pending[0].set()
            self.reject(str(exc))
            m.msg(f"Параллельно поверхности: {exc}", "warn")

    def _after_turn(self, m):
        t = self._turn
        if m.stop_requested() or m.arm is None:
            raise RuntimeError("Поворот остановлен. Фреза могла остаться в промежуточном положении")
        if m.job is not None or not m.arm.is_motion_done():
            t["since"] = None
            return
        now = time.monotonic()
        if t["since"] is None:
            t["since"] = now
        if now - t["since"] < SETTLE_S:
            return
        if U.axis_angle_deg(m._read_pose(), [0., 0., 0., *t["target"]]) > .15:
            raise RuntimeError("Поворот не завершён. Проверьте руку и снимите заново")
        self._start(m, before=t["deg"])
