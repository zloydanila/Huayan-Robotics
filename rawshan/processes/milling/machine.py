"""Фрезерный «станок» без станции: UCS детали «по фрезе», ноль программы, программа, «Проверить» и запуск
очередью MoveL / MoveC (stream.py). UCS: кончик фрезы в ноль детали, вдоль +X, вдоль +Y; Z -- против оси фрезы;
фреза всю программу под тем же углом, что в нуле, поэтому длина фрезы не нужна. Нужны только рука (ElfinArm или tests/fakes.FakeArm) и функция сообщений.
Камера нужна только для автоматической карты Z. Им пользуется отдельное приложение фрезеровщика (apps/mill).

Это перенос MillingProcess (process.py) с теми же формулами и проверками, только:
  * self.st.arm -> self.arm, self.st._msg -> self.msg, задание запуска -> self.job (было st._scan);
  * пределы руки для «Проверить» читаются в on_connect() (было -- станция при подключении);
  * подтверждение дальнего хода -- своё (_long_move_ok), heartbeat -- забота сервиса;
  * такт tick(): поза, очередь запуска, шаги проверки -- сервис зовёт его ~20 раз в секунду.

Как пользоваться:
    m = Machine(arm, msg, store_file)     # msg(text, level="info"|"warn"|"error")
    m.on_connect()                        # после подключения руки
    m.command("ucs_point", n=1) ...       # команды страницы (COMMANDS), ошибки -- RuntimeError с текстом
    m.tick()                              # в цикле сервиса
    m.snapshot()                          # состояние для страницы
"""
from concurrent.futures import Future
from copy import copy
import threading
import json
import math
import os
import re
import time

import numpy as np

from rawshan.scan import scan_region as SR
from rawshan.processes.milling import check as C
from rawshan.processes.milling import programs as P
from rawshan.processes.milling import servo as SV, telemetry
from rawshan.processes.milling import stream as S
from rawshan.processes.milling import level as L
from rawshan.processes.milling import twist as T
from rawshan.processes.milling.surface import MAX_Z, Survey
from rawshan.processes.milling.guided import Guide
from rawshan.processes.milling import scan_map as SM, scan_extension, scan_reuse
from rawshan.processes.milling.setup_walk import MAX_TOUCH_DEG, SetupGuide, orient, setup_axes
from rawshan.processes.milling import ucs as U, wrist
from rawshan.hw.arm import elfin_kinematics as KIN

CHECK_VERIFY_EVERY = 10            # проверка G-code: IK -- наша модель E10-L, контроллер сверяет каждую N-ю точку
CHECK_MODEL_TOL_DEG = 0.5          # модель разошлась с контроллером больше -- дальше вся проверка через контроллер
CHECK_CALLS_PER_TICK = 400          # расчётов кинематики за такт -- не больше, и не дольше CHECK_TICK_BUDGET_S
CHECK_TICK_BUDGET_S = 0.08           # (было 20 за такт + пауза 50 мс: ~210 в секунду, TEST_RELIEF2 -- 2,5 мин;
                                     #  джог в это время -- повтор раз в 100 мс, сторож 300 мс: успевает)
CHECK_LIVE_S = 0.20                # показания позы в панели только во время неподвижного расчёта IK
MAX_MARKS = 3000                     # отмеченные точки проверки для 3D-просмотра
LONG_MOVE_MM = 150.0                 # дальше -- нужно второе нажатие
CONFIRM_WINDOW_S = 10.0
TILT_STEP_DEG = 1.0                  # поворот фрезы -- шагами по градусу, кончик на месте
CAMERA_RISE_MM = 3.0                 # точка 2 дальше от плоскости снимка -- деталь сдвинута или касание неверное
TILT_MM_S = 10.0                     # скорость фланца при повороте
TOOL_TO_PART_WARN_DEG = 2.0          # фреза к плоскости детали (по трём касаниям) -- предупредить
ALIGN_MAX_DEG = 30.0                 # «Выровнять вниз» -- только если фреза уже почти вертикальна
UCS_CORNER_MARGIN_MM = 3.0           # углы для точек 2-4 -- за габаритом резания программы на столько
UCS_TRAVEL_MM = 10.0                 # «Подвезти к точке»: переезд на такой высоте над плоскостью точки 1
UCS_APPROACH_MM = 5.0                # ... и остановка над поверхностью на столько (касание -- кнопками)
UCS_GOTO_MM_S = 20.0                 # скорость подвоза
STREAM_AHEAD = 30                    # команд в очереди контроллера наперёд
_UCS_NAME = re.compile(r"^[\w\- .Ѐ-ӿ]{1,40}$")

# команды страницы и их аргументы (сервер пропускает только эти)
COMMANDS = {
    "surface_setup_start": {"rev", "owner", "kind", "size", "clearance", "turn", "grid_wait"},
    "surface_setup": {"rev", "kind", "size", "clearance", "turn", "grid_wait"},
    "surface_plan": {"rev", "clearance"},
    "surface_adaptive": {"rev", "clearance", "count"},
    "surface_control": {"rev", "clearance"},       # контрольные касания после скана
    "surface_rescan": {"rev", "clearance"},
    "surface_verify": {"rev", "clearance", "count"},
    "surface_discard": {"rev"},
    "surface_start": {"rev", "owner"},
    "surface_step": {"rev", "owner", "step"},
    "surface_next": {"rev", "owner"},
    "surface_hold": {"rev", "owner", "dir", "speed"},   # «держать» в ожидании касания, повтор каждые 100 мс
    "surface_release": {"rev", "owner"},
    "surface_mode": {"mode", "size", "rev"},
    "surface_scan": {"rev", "marks"},
    "surface_anchor": {"n", "u", "v", "rev", "pixels"},
    "surface_touch": {"rev"},
    "surface_undo": {"rev"},
    "surface_apply": {"rev", "reset_z"},
    "surface_shift": {"rev", "x", "y"},
    "surface_extend": {"rev", "clearance"},
    "surface_extend_start": {"rev", "owner"},
    "surface_expand": {"rev", "x", "y"},
    "ucs_point": {"n"},             # 1, 2, 3, 4: кончик фрезы здесь -- точка n (0, +X, +Y, дальний угол)
    "ucs_point_clear": {"n"},       # забыть точку n (4 -- без поправки по дальнему углу)
    "ucs_save": {"ucs"},
    "ucs_load": {"ucs"},
    "ucs_delete": {"ucs"},
    "zero_xy": set(),              # XY здесь, высота по поверхности
    "zero_here": {"x", "y", "z"},             # ноль программы = кончик здесь (в UCS)
    "zero_reset": set(),            # ноль программы = начало UCS (точка 1)
    "program": {"program"},
    "check": set(),
    "check_cancel": set(),
    "run": {"lift", "force", "from_line", "period_ms", "servo_fast"},  # lift > 0: прогон в воздухе, вся программа выше на столько мм;
                                    # force=1 -- прогон в воздухе несмотря на красные точки проверки;
                                    # from_line > 0 -- продолжить со строки (подъём, подход, дальше по программе)
    "pause": set(),
    "resume": set(),                # после паузы / просьбы включить шпиндель
    "stop": set(),
    "speed": {"pct"},               # override контроллера, 1..100 %
    "mode": {"mode"},               # как рука едет программу: "queue" -- очередь MoveL / MoveC (проверено),
                                    # "servo" -- поток ServoEsJ (servo.py: скорость не зависит от длины отрезков)
    "limits": {"feed", "rapid", "acc", "blend", "merge"},  # подача, холостой ход (мм/с), ускорение (мм/с²),
                                    # скругление углов и допуск слияния почти прямых отрезков (мм)
    "tool_axis": {"ax", "ay"},      # ось фрезы к фланцу: поворот вокруг X, потом Y фланца, градусы (0, 0 = соосно)
    "tool_axis_down": set(),        # фреза сейчас смотрит строго вниз -- посчитать ось фрезы к фланцу
    "tool_axis_from_points": set(),  # фреза стояла перпендикулярно детали: ось фрезы -- по нормали трёх касаний, потом UCS
    "part_frame": {"turn", "kind"},
    "ucs_goto": {"n"},              # подвезти фрезу к углу программы для точки n (2, 3, 4): отход, переезд, над деталью
    "ucs_camera": set(),            # UCS: ноль -- точка 1, X -- к точке 2, наклон -- по снимку камеры (level.py)
    "align_down": set(),            # довернуть фрезу строго вертикально вниз
    "ucs_tool": set(),              # UCS «по фрезе»: начало -- точка 1, Z против оси фрезы, X -- к точке 2, +Y -- в сторону точки 3;
                                    # ориентация фрезы всю программу -- как в точке 1
}
LIMITS = dict(feed=(1.0, 200.0), rapid=(1.0, 300.0), acc=(50.0, 2500.0), blend=(0.0, 2.0),
              merge=(0.0, 0.2))   # допустимые диапазоны
# (ускорение: SetLinearMaxAcc контроллера -- до 2500 мм/с²; подача и холостой ход -- ещё и не больше
#  линейной скорости контроллера, она читается при подключении)
LIMIT_NAMES = {"feed": "подача", "rapid": "холостой ход", "acc": "ускорение", "blend": "скругление",
               "merge": "допуск слияния"}


def _plan_times(cmds, acc=None):
    """Накопленное время по плану при 100 %, с: [0, t1, t1 + t2, ...]. Отрезок короче, чем нужно на разгон
    до своей скорости (v²/a), -- разгон и торможение (2·√(L/a)): так контроллер и едет короткие отрезки
    G-code (скругление на них -- 0,4 длины, почти ноль); длинный -- L/v."""
    out, t = [0.0], 0.0
    a = float(acc) if acc else None
    for c in cmds:
        t += float(c.get("dwell_s") or 0.0)             # G4 before this command
        L, v = float(c.get("length") or 0.0), max(float(c.get("speed") or 1.0), 1e-3)
        t += 2.0 * math.sqrt(L / a) if a and L < v * v / a else L / v
        t += float(c.get("post_dwell_s") or 0.0)
        out.append(t)
    return out


REMAINING_MIN_PLAN_S = 5.0          # пока пройдено меньше по плану -- остаток по плану, без поправки
REMAINING_WINDOW_S = 60.0           # замедление руки -- по последней минуте движения: на CAM-программе одни
                                    # места -- тысячи коротких отрезков, другие -- длинные ходы; и ползунок %
                                    # меняют на ходу (04.12: средняя с начала при 30 % -> 100 % давала
                                    # «полчаса» на последние 15 % программы)


def _remaining_tick(job, pct):
    """Из такта: пройденное по плану в пересчёте на ползунок (план при 100 % / доля) и время в движении --
    в историю для окна."""
    plan = job.get("plan")
    if not plan:
        return
    done = plan[min(job["cur"], len(plan) - 1)]
    f = max(pct, 1) / 100.0
    job["plan_scaled"] = job.get("plan_scaled", 0.0) + max(0.0, done - job.get("plan_seen", 0.0)) / f
    job["plan_seen"] = done
    h = job.setdefault("hist", [])
    h.append((job.get("t_move", 0.0), job["plan_scaled"]))
    while len(h) > 2 and h[1][0] < h[-1][0] - REMAINING_WINDOW_S:
        h.pop(0)


def _remaining(job, pct=100):
    """Остаток времени: оставшийся план при нынешнем ползунке, умноженный на то, во сколько раз рука
    медленнее плана за последнюю минуту движения. Паузы не считаются."""
    plan = job.get("plan")
    if not plan:
        return {}
    k = min(job["cur"], len(plan) - 1)
    done, total = plan[k], plan[-1]
    ratio = None
    h = job.get("hist") or []
    if len(h) >= 2 and h[-1][1] - h[0][1] >= REMAINING_MIN_PLAN_S:
        ratio = (h[-1][0] - h[0][0]) / (h[-1][1] - h[0][1])
    elif done >= REMAINING_MIN_PLAN_S:                               # окна ещё нет -- с начала программы
        ratio = job.get("t_move", 0.0) / (job.get("plan_scaled") or done)
    left = (total - done) / (max(pct, 1) / 100.0) * (ratio if ratio else 1.0)
    return dict(remaining_s=round(left), plan_pct=round(100.0 * done / total, 1) if total else 0.0,
                slow=None if ratio is None else round(ratio, 1))


class Machine:
    def __init__(self, arm, msg, store_file):
        self.arm = arm                    # None -- не подключено
        self.msg = msg
        self.trace_root = self.trace = None
        self.trace_error = ""
        self.recent_messages = lambda: []
        self.store_file = store_file
        self.guide = self.survey = self.scanning = None
        self._capture_thread = None
        self._scan_deadline = 0.
        self.capture_error = ""
        self.surface_method = "fast"
        self.surface_rev = time.time_ns() // 1000
        self.axes_rev = self.surface_rev  # guards manual commands from a stale browser
        self.surface_notice = ""
        self.pose = None                  # последняя поза фланца (база), обновляет tick()
        self.points = [None, None, None, None]  # кончик фрезы, база, мм: ноль, +X, +Y, дальний угол
        self.point_poses = [None, None, None, None]   # поза фланца в момент снятия точки
        self.twist = None                 # поправка Z по точке 4 (twist.Twist) или None
        self.fixed_rpy = None             # UCS «по фрезе»: углы фланца на всю программу (как в точке 1)
        self.surface_normal = None        # нормаль детали в базе по снимку (apps/mill/level.py): dict(normal, corrected)
        self.ucs_source = "touch"         # "camera" -- наклон UCS снят камерой: резать только с картой Z
        self.part_axes = None             # предварительные оси детали до UCS (part_frame): dict(rot, rpy, kind)
        self._corners = None              # углы программы для точек UCS: (имя программы, dict) -- ucs_targets()
        self.ucs = None                   # [x, y, z, rx, ry, rz]
        self.ucs_name = ""
        self.zero = [0.0, 0.0, 0.0]       # ноль программы в UCS
        self.program = ""
        self.build = dict(version="S18.9", revision=None, servo_stride=SV.IK_EVERY,
                          check_stride=CHECK_VERIFY_EVERY)
        self.last_servo_error = None
        self.j6_live = None
        self._j6_next = 0.
        self.check = None                 # отчёт последней проверки
        self._check_job = None            # идущая проверка
        self.job = None                   # идущая программа (очередь команд)
        self.resume_at = None             # где прервалась последняя программа: dict(program, line, lift)
        self.limits = self.vmax = self.space = None   # пределы руки для проверки (on_connect)
        self.lin_vmax = None                           # линейная скорость контроллера, мм/с (on_connect)
        self._confirm = None
        self.touch_seq = 0
        self.stop_requested = lambda: False
        self._speed_pct = 30
        self._ovr_pending = None
        self._walk_ovr = False         # обход поднял override до 100% -- вернуть ползунок после
        self._store = self._load_store()

    # --- подключение -----------------------------------------------------------------------------------

    def on_connect(self, arm=None):
        """Сервис зовёт сразу после подключения руки: пределы суставов, их скорости, рабочее пространство."""
        if arm is not None:
            self.arm = arm
        for attr, fn in (("limits", "read_joint_limits"), ("vmax", "read_joint_max_vel"),
                         ("space", "read_safety_space")):
            try:
                setattr(self, attr, getattr(self.arm, fn)())
            except Exception as e:            # noqa: BLE001 -- проверка просто будет без этого предела
                setattr(self, attr, None)
                self.msg(f"не прочитано {fn}: {e} -- проверка будет без этого", "warn")
        try:
            self.lin_vmax = float(self.arm.read_linear_max_vel())
        except Exception:                     # noqa: BLE001 -- тогда только наш потолок
            self.lin_vmax = None

    def _trace_begin(self):
        if not self.trace_root:
            return
        self.trace = None
        self.trace_error = ""
        try:
            state = self.snapshot()
            folder = getattr(self.survey, "folder", None)
            self.trace = telemetry.Trace(self.trace_root, self.job["t0"], state, self.job,
                                         folder, self.recent_messages(),
                                         reuse=getattr(self.survey, "trace_reuse", None))
        except Exception as exc:
            self.trace_error = str(exc) or "Журнал недоступен"

    def _trace_end(self, reason):
        if self.trace and not self.trace.closed:
            self.trace.close(time.monotonic(), reason)

    def _record(self, kind, **fields):
        if self.trace and not self.trace.closed:
            self.trace.put(time.monotonic(), kind, **fields)

    def on_disconnect(self):
        self._trace_end("disconnect")
        self.j6_live = None
        self._j6_next = 0.
        self.axes_rev += 1
        self.part_axes = self.surface_normal = None
        self._drop_map()
        self.job = None
        self._changed()
        self.arm = None
        self.pose = None
        self._ovr_pending = None

    # --- хранение: инструмент + именованные UCS ------------------------------------------------------

    def _load_store(self):
        try:
            with open(self.store_file, encoding="utf-8") as f:
                d = json.load(f)
        except (OSError, ValueError):
            d = {}
        d.setdefault("ucs", {})
        d.setdefault("limits", dict(feed=S.RUN_MAX_MM_S, rapid=C.RUN_RAPID_MM_S, acc=S.ACC_MM_S2))
        d["limits"].setdefault("blend", S.BLEND_MM)
        d["limits"].setdefault("merge", S.MERGE_TOL_MM)
        d.setdefault("tool_axis", [0.0, 0.0])
        d.setdefault("mode", "queue")
        return d

    def _save_store(self):
        os.makedirs(os.path.dirname(self.store_file) or ".", exist_ok=True)
        with open(self.store_file, "w", encoding="utf-8") as f:
            json.dump(self._store, f, ensure_ascii=False, indent=1)

    # Длина фрезы не нужна: фреза всю программу стоит под тем же углом, что в нуле, поэтому кончик смещён от
    # фланца на один и тот же вектор и идёт ровно туда же, куда фланец. «Кончик» в расчётах = фланец.
    tcp_offset = (0.0, 0.0, 0.0)

    def _tcp(self):
        return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    def _tip(self, pose):
        """Точка фрезы (база, мм) для позы фланца -- сам фланец (см. tcp_offset)."""
        return [float(v) for v in pose[:3]]

    def _read_pose(self):
        pose = self.arm.read_tcp_pose().as_tuple()
        if len(pose) != 6 or not all(math.isfinite(v) for v in pose):
            raise RuntimeError("Контроллер вернул некорректную позу фланца")
        return pose

    def _need_arm(self):
        if self.arm is None:
            raise RuntimeError("сначала подключитесь к роботу")
        if self.job is not None:
            raise RuntimeError("рука в движении -- сначала остановите её")

    def _changed(self):
        """Сменились UCS / ноль / инструмент / программа: прошлая проверка больше не годится."""
        self.check_cancel(quiet=True)
        self.check = None
        self._confirm = None
        self.resume_at = None

    def _invalidate_ucs(self):
        self.axes_rev += 1
        self._drop_map()
        self.ucs = self.fixed_rpy = self.twist = None
        self.ucs_source = "touch"
        self.ucs_name = ""
        self.zero = [0.0] * 3
        self._changed()

    def _working_pose(self):
        C.require_frame(self.arm)
        if not self.arm.is_motion_done():
            raise RuntimeError("Рука ещё движется")
        pose = self._read_pose()
        if self.fixed_rpy is not None:
            C.require_orientation(pose, self.fixed_rpy)
            if not self.tool_to_part_deg <= C.TILT_MAX_DEG:
                raise RuntimeError("Ось фрезы не согласуется с нормалью UCS. Проверьте ось и касания")
        return pose

    # --- команды -------------------------------------------------------------------------------------

    def command(self, name, **kw):
        """Команда страницы по имени (COMMANDS). Неверная -- RuntimeError."""
        if name not in COMMANDS:
            raise RuntimeError(f"неизвестная команда {name}")
        kw = {k: v for k, v in kw.items() if k in COMMANDS[name]}
        if name in ("surface_hold", "surface_release"):
            # Все повторы привязаны к одному ожиданию. Отпускание принимаем и со старой ревизией.
            if not self.guiding:
                if name == "surface_hold":
                    raise RuntimeError("Нет активного обхода")
                return
            self._need_arm()
            if name == "surface_hold":
                valid = {self.surface_rev}
                if self.guide.phase == "hold":
                    valid.add(self.guide.hold_rev)
                if kw.get("rev") not in valid or self.stop_requested():
                    raise RuntimeError("Ожидание касания изменилось. Отпустите кнопку подвода")
                self.guide.hold(self, kw.get("owner"), {"z+": 1, "z-": -1}.get(kw.get("dir")), kw.get("speed"))
            else:
                self.guide.release(self, kw.get("owner"))
            self._changed()
            return
        if self.guiding and name not in ("stop", "surface_step", "surface_next"):
            raise RuntimeError("Идёт обход поверхности. Для отмены нажмите СТОП")
        if self.job is not None and name in ("ucs_tool", "ucs_load", "ucs_point_clear", "tool_axis", "part_frame", "ucs_goto",
                                             "tool_axis_from_points",
                                             "tool_axis_down", "zero_reset", "program"):
            raise RuntimeError("Нельзя менять параметры детали во время движения")
        if self.scanning and name != "stop":
            raise RuntimeError("Идёт съёмка. Дождитесь кадра или нажмите Стоп")
        if name.startswith("surface_"):
            self._need_arm()
            if self._check_job or self.stop_requested():
                raise RuntimeError("Дождитесь конца проверки или остановки")
            if kw.pop("rev", None) != self.surface_rev:
                raise RuntimeError("Карта уже изменилась. Проверьте текущий шаг")
            if name not in ("surface_mode", "surface_setup") and self._discard_stale_program_state():
                raise RuntimeError(self.surface_notice)
            if name in ("surface_shift", "surface_extend", "surface_expand") and self.guide is not None:
                raise RuntimeError("Сначала снимите план обхода")
            if name == "surface_discard":
                if self.guide is None or self.guide.active or isinstance(self.guide, SetupGuide):
                    raise RuntimeError("Можно снять только неподтверждённый план поверхности")
                self.guide = None
                self.surface_rev += 1
                self.surface_notice = ""
                return
            if name in ("surface_step", "surface_next", "surface_start", "surface_setup_start", "surface_extend_start"):
                if not self.guide:
                    raise RuntimeError("Сначала рассчитайте маршрут")
            else:
                if name not in ("surface_mode", "surface_setup") and self.survey is None:
                    raise RuntimeError("Сначала выберите режим карты")
                self.guide = None
            getattr(self, name)(**kw)
            self.surface_rev += 1
            self.surface_notice = ""
            self._changed()
            return
        if name == "run" and self.job is None and self._store.get("mode") == "servo":
            try:
                return self.run(**kw)
            except (RuntimeError, ValueError) as exc:
                # A second click after an abort must not erase the failed controller operation.
                if not self.last_servo_error or self.last_servo_error.get("phase") == "preflight":
                    self._servo_failure(str(exc), servo_fast=kw.get("servo_fast") is True)
                raise
        return getattr(self, {"program": "open_program", "speed": "set_speed", "mode": "set_mode",
                              "check": "start_check", "limits": "set_limits",
                              "tool_axis": "set_tool_axis"}.get(name, name))(**kw)

    def set_mode(self, mode="queue"):
        if mode not in ("queue", "servo"):
            raise RuntimeError("режим движения: queue или servo")
        self._store["mode"] = mode
        self._save_store()
        self.msg("Движение по программе: " + ("ПОТОК (ServoEsJ) -- проба: первый раз прогоном в воздухе, рука на СТОП; "
                                              "скорость (ползунок %) -- на весь кусок до остановки, пауза = СТОП"
                                              if mode == "servo" else "очередь MoveL / MoveC") +
                 (" (со следующего запуска)" if self.job else ""))

    @property
    def limits_run(self):
        return dict(self._store["limits"])

    @property
    def limits_range(self):
        """Допустимые диапазоны полей -- с учётом линейной скорости контроллера."""
        out = {k: list(v) for k, v in LIMITS.items()}
        if self.lin_vmax:
            for k in ("feed", "rapid"):
                out[k][1] = max(out[k][0], min(out[k][1], self.lin_vmax))
        return out

    def set_limits(self, feed=None, rapid=None, acc=None, blend=None, merge=None):
        """Макс. подача, скорость холостых ходов (мм/с), ускорение (мм/с²) -- для следующего запуска. Во время
        программы скорость меняет только ползунок % (override контроллера)."""
        lim = self.limits_run
        rng = self.limits_range
        for k, v in (("feed", feed), ("rapid", rapid), ("acc", acc), ("blend", blend), ("merge", merge)):
            if v is None:
                continue
            lo, hi = rng[k]
            v = float(v)
            if not lo <= v <= hi:
                raise RuntimeError(f"{LIMIT_NAMES[k]}: {lo:g}…{hi:g}" +
                                   (" (предел контроллера)" if k in ("feed", "rapid") and self.lin_vmax and hi == self.lin_vmax else ""))
            lim[k] = round(v, 3 if k in ("blend", "merge") else 1)
        if lim != self.limits_run:
            self._store["limits"] = lim
            self._changed()
        self._save_store()
        self.msg(f"Запуск: подача до {lim['feed']:g} мм/с, холостой ход {lim['rapid']:g} мм/с, "
                 f"ускорение {lim['acc']:g} мм/с², скругление углов {lim.get('blend', S.BLEND_MM):g} мм, "
                 f"допуск слияния {lim.get('merge', S.MERGE_TOL_MM):g} мм" +
                 (" (для следующего запуска)" if self.job else ""))

    def _tool_rpy(self, pose):
        if self.fixed_rpy is not None:                # UCS «по фрезе»: как поставили в нуле
            return tuple(self.fixed_rpy)
        return C.tool_rpy(self.ucs, pose[3:6])

    @property
    def tool_axis_verified(self):
        """Ось фрезы взята по касаниям поверхности (tool_axis_from_points), а не задана руками / «смотрит вниз»:
        только такой оси доверяет «Подвезти к точке» (по неверной оси «стена» выглядит «столом»)."""
        return self._store.get("tool_axis_src") == "touches"

    @property
    def tool_axis(self):
        return tuple(float(v) for v in self._store["tool_axis"])

    def _cutter_dir(self, rpy):
        """Куда смотрит фреза (база, единичный вектор) при углах фланца rpy."""
        ax, ay = self.tool_axis
        return U.rot(*rpy) @ C._rx(ax) @ C._ry(ay) @ np.array([0.0, 0.0, 1.0])

    def set_tool_axis(self, ax=0.0, ay=0.0):
        ax, ay = float(ax), float(ay)
        if not (-180.0 <= ax <= 180.0 and -180.0 <= ay <= 180.0):
            raise RuntimeError("ось фрезы к фланцу: углы от −180 до 180°")
        self._store["tool_axis"] = [round(ax, 2), round(ay, 2)]
        self._store["tool_axis_src"] = "manual"
        self._save_store()
        self.part_axes = None
        self._invalidate_ucs()
        self.msg("Ось фрезы " + ("соосна фланцу" if ax == ay == 0 else f"к фланцу: {ax:g}° вокруг X, {ay:g}° вокруг Y") +
                 (" -- UCS «по фрезе» снимите заново" if any(self.points) else ""))

    def tool_axis_down(self):
        """Фреза сейчас смотрит строго вниз (по уровню): направление вниз в осях фланца -> углы ax, ay оси фрезы."""
        if self.arm is None:
            raise RuntimeError("сначала подключитесь к роботу")
        d = U.rot(*self._read_pose()[3:6]).T @ np.array([0.0, 0.0, -1.0])
        ay = math.degrees(math.asin(max(-1.0, min(1.0, float(d[0])))))
        ax = math.degrees(math.atan2(-float(d[1]), float(d[2])))
        self._store["tool_axis"] = [round(ax, 2), round(ay, 2)]
        self._store["tool_axis_src"] = "down"
        self._save_store()
        self.part_axes = None
        self._invalidate_ucs()
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(d[2])))))
        self.msg(f"Ось фрезы взята: к оси фланца {tilt:.1f}° (X {ax:.1f}°, Y {ay:.1f}°). "
                 + ("UCS «по фрезе» -- «Посчитать заново» (точки снимать не нужно, если фрезу между ними не поворачивали)"
                    if self.fixed_rpy is not None or any(self.points) else "Теперь снимайте точки UCS"))

    def tool_axis_from_points(self):
        """Ось фрезы без калибровки над столом: фреза при касаниях стояла перпендикулярно детали, значит смотрит
        против нормали плоскости точек 1, 2, 3. Сторона нормали: деталь почти горизонтальна -- фреза сверху,
        иначе (стена) -- со стороны робота. Потом UCS как обычно (ucs_tool)."""
        p1, p2, p3 = self.points[:3]
        q1 = self.point_poses[0]
        if p1 is None or p2 is None or p3 is None or q1 is None:
            raise RuntimeError("нужны точки 1, 2 и 3")
        n = np.cross(np.subtract(p2, p1), np.subtract(p3, p1))
        if np.linalg.norm(n) < 1e-6:
            raise RuntimeError("точки 1, 2, 3 на одной прямой")
        n = n / np.linalg.norm(n)
        if abs(float(n[2])) >= math.cos(math.radians(45.0)):
            wall, sign = False, 1.0 if n[2] > 0 else -1.0                # стол: от детали -- вверх
        else:
            wall = True
            to_robot = -np.array([p1[0], p1[1], 0.0])                     # стена: от детали -- к роботу
            sign = 1.0 if float(n @ to_robot) > 0 else -1.0
        n = n * sign                                                      # от детали к фрезе
        d = U.rot(*q1[3:6]).T @ -n                                        # куда смотрит фреза, в осях фланца
        ay = math.degrees(math.asin(max(-1.0, min(1.0, float(d[0])))))
        ax = math.degrees(math.atan2(-float(d[1]), float(d[2])))
        old, old_src = self.tool_axis, self._store.get("tool_axis_src")
        self._store["tool_axis"] = [round(ax, 2), round(ay, 2)]
        self._store["tool_axis_src"] = "touches"
        self.part_axes = None
        self._invalidate_ucs()
        try:
            self.ucs_tool()
        except Exception:
            self._store["tool_axis"] = list(old)
            self._store["tool_axis_src"] = old_src
            raise
        self._save_store()
        self.msg(f"Ось фрезы взята по касаниям ({'стена' if wall else 'стол'}): к фланцу X {ax:.1f}°, Y {ay:.1f}° "
                 f"(было {old[0]:g}°, {old[1]:g}°). Фреза считается перпендикулярной детали")

    def part_frame(self, kind=None, turn=0):
        """Confirm the normal. Before UCS choose XY together, after UCS use the measured axes."""
        self._need_arm()
        self._confirm = None
        C.require_frame(self.arm)
        if not self.arm.is_motion_done():
            raise RuntimeError("Дождитесь остановки руки")
        pose = self._read_pose()
        axes = orient(self._part_axes(pose), turn)
        if not np.isfinite(axes["rot"]).all():
            raise RuntimeError("Некорректная ось фрезы. Задайте три касания вручную и посчитайте UCS")
        if axes["kind"] == "table" and axes["rot"][2, 2] <= 0:
            raise RuntimeError("Для стола фреза должна смотреть вниз. Проверьте ось инструмента и ориентацию")
        if self.ucs is not None:
            if kind not in (None, "ucs") or turn:
                raise RuntimeError("Направление уже задано касаниями. Для новой детали сначала запишите точку 1")
            # A ready UCS always wins, even when it is opposite to the defaults
            # or not a multiple of 90 degrees in base coordinates.
            measured = U.rot(*self.ucs[3:6])
            if float(axes["rot"][:, 2] @ measured[:, 2]) < math.cos(math.radians(2)):
                raise RuntimeError("Ось расходится с текущей UCS. Проверьте угол и касания")
            axes.update(rot=measured, turn=None)
        elif kind == "level":
            if not self.tool_axis_verified:
                raise RuntimeError("Сначала проверьте ось фрезы по трём ручным касаниям")
            axes, _ = setup_axes(self, pose, kind, turn)
        elif kind not in (None, axes["kind"]):
            raise RuntimeError("Положение фрезы изменилось. Сверьте тип поверхности и направление")
        self.axes_rev += 1
        self.part_axes = axes
        source = "по касаниям UCS" if self.ucs is not None else f"по фрезе, поворот {turn}°"
        if kind == "level":
            source = f"по XY базы, поворот {turn}°"
        self.msg(f"Оси детали {source}. Z− к детали, Z+ от неё. Фрезу больше не поворачивайте")
        if not self.tool_axis_verified:
            self.msg("Ось фрезы не взята по касаниям: «Подвезти к точке» недоступно. Снимите три точки вручную и "
                     "нажмите «Посчитать UCS» -- ось возьмётся по поверхности, дальше подвоз заработает", "warn")

    def _part_axes(self, pose):
        z = -self._cutter_dir(pose[3:6])
        up = np.array([0.0, 0.0, 1.0])
        if abs(float(z @ up)) < math.cos(math.radians(45.0)):
            kind = "wall"
            x = np.cross(up, z)
        else:
            kind = "table"
            x = np.array([1.0, 0.0, 0.0]) - z * float(z[0])
        x = x / np.linalg.norm(x)
        y = np.cross(z, x)
        return dict(rot=np.column_stack([x, y, z]), rpy=[float(a) for a in pose[3:6]], kind=kind)

    def _targets_snapshot(self):
        try:
            return self.ucs_targets()
        except Exception as e:                    # noqa: BLE001 -- снимок не должен падать
            return dict(ok=False, reason=str(e))

    def jog_rpy(self):
        """Углы фланца, которые держит джойстик: как при касании точки 1, а до неё -- как при «Фреза перпендикулярно
        детали». None -- не держать (ни того, ни другого)."""
        if self.points[0] is not None and self.point_poses[0] is not None:
            return [float(a) for a in self.point_poses[0][3:6]]
        if self.part_axes is not None:
            return list(self.part_axes["rpy"])
        return None

    def jog_axes(self, pose=None):
        """Оси для джойстика «оси детали» (столбцы -- X, Y, Z в базе): UCS, а до неё -- оси по фрезе."""
        if self.ucs is not None:
            return U.rot(*self.ucs[3:6])
        a = self.part_axes
        if a is None:
            raise RuntimeError("Оси детали: нажмите «Фреза перпендикулярно детали» или задайте UCS")
        if pose is not None:
            from rawshan.scan.scan_region import rotation_diff_deg
            if rotation_diff_deg((0, 0, 0, *pose[3:6]), (0, 0, 0, *a["rpy"])) > 0.5:
                raise RuntimeError("Фрезу повернули после «Фреза перпендикулярно детали» -- нажмите её заново")
        return a["rot"]

    def ucs_tool(self):
        """UCS по трём касаниям: начало -- кончик в точке 1, плоскость XY -- через касания 1, 2, 3 (Z -- нормаль к
        ней, от детали к фрезе), X -- к точке 2 (в плоскости), Y -- поперёк X в сторону точки 3 (иначе система была
        бы зеркальной -- ошибка с подсказкой). Высота поверхности в крайних точках фигуры попадает в UCS: наклон
        стола или просадка руки между ними учтены. Фреза всю программу под той ориентацией, что в точке 1 (к
        плоскости она может стоять чуть наклонно -- это показывается), поэтому длина фрезы не нужна."""
        self._invalidate_ucs()
        p1, p2, p3, p4 = self.points
        q1 = self.point_poses[0]
        if p1 is None or p2 is None or p3 is None or q1 is None:
            raise RuntimeError("нужны точка 1 (ноль), точка 2 (вдоль +X) и точка 3 (вдоль +Y)")
        for point, pose in zip(self.points, self.point_poses):
            if point is None:
                continue
            if pose is None:
                raise RuntimeError("Нет ориентации касания. Снимите точки заново")
            C.require_orientation(pose, q1[3:6])
        v, w = np.subtract(p2, p1), np.subtract(p3, p1)
        if np.linalg.norm(v) < 20.0:
            raise RuntimeError("точка 2 ближе 2 см к нулю -- отведите её дальше вдоль края")
        if np.linalg.norm(w) < 20.0:
            raise RuntimeError("точка 3 ближе 2 см к нулю -- отведите её дальше вдоль края")
        n = np.cross(v, w)
        if np.linalg.norm(n) < 0.05 * np.linalg.norm(v) * np.linalg.norm(w):        # меньше ~3° между 0→2 и 0→3
            raise RuntimeError("точки 1, 2, 3 почти на одной прямой -- точку 3 снимите вдоль другого края")
        up = -self._cutter_dir(q1[3:6])                                   # от детали к фрезе
        z = n / np.linalg.norm(n)
        if float(z @ up) < 0:                                             # точка 3 справа от 0→2: зеркально
            raise RuntimeError("точка 3 не с той стороны: при таком X ось +Y смотрит в другую сторону (иначе "
                               "деталь вырежется зеркально). Поменяйте края местами: точку 2 снимите вдоль края, где "
                               "была точка 3, а точку 3 -- вдоль края, где была точка 2. Или возьмите ноль в другом углу")
        if float(z @ up) < math.cos(math.radians(C.TILT_MAX_DEG)):
            raise RuntimeError("Ось фрезы не согласуется с нормалью детали. Проверьте калибровку оси и порядок точек")
        x = v - z * float(v @ z)
        x = x / np.linalg.norm(x)
        y = np.cross(z, x)
        wy = float(w @ y)
        edge = math.degrees(math.atan2(abs(float(w @ x)), wy))          # отклонение края 0→3 от оси Y
        u = [*[float(a) for a in p1], *U.rpy(np.column_stack([x, y, z]))]
        self._drop_map()
        self.ucs, self.ucs_name, self.zero = [round(a, 4) for a in u], "", [0.0, 0.0, 0.0]
        self.ucs_source = "touch"
        self.fixed_rpy = [round(float(a), 4) for a in q1[3:6]]
        self.twist = None
        if p4 is not None:                            # дальний угол: поправка Z (twist.py)
            try:
                self.twist = T.Twist(*(U.to_ucs(self.ucs, p) for p in (p2, p3, p4)))
            except T.TwistError as e:
                self._invalidate_ucs()
                raise RuntimeError(f"Точка 4: {e}. Переснимите её или явно уберите поправку") from e
        self._changed()
        tool_deg = math.degrees(math.acos(max(-1.0, min(1.0, float(z @ up)))))
        if self.part_axes is not None:
            off = math.degrees(math.acos(max(-1.0, min(1.0, float(z @ self.part_axes["rot"][:, 2])))))
            if off > 5.0:
                self.msg(f"Плоскость касаний отличается от «перпендикулярно детали» на {off:.1f}°: фреза стояла не "
                         "перпендикулярно или касания неточные", "warn")
        self.msg(f"UCS по трём касаниям: начало в точке 1, X к точке 2 ({float(v @ x):.1f} мм), +Y к точке 3 "
                 f"({wy:.1f} мм), плоскость XY -- через касания. Фреза к ней под {tool_deg:.2f}°, весь путь -- под тем "
                 "же углом, что в точке 1")
        if self.part_axes is not None:
            self.part_axes = dict(self.part_axes, rot=U.rot(*self.ucs[3:6]), turn=None)
        if edge > 3.0:
            self.msg(f"Край 1→3 отходит от оси Y на {edge:.1f}°: края детали не под прямым углом (или точки сняты "
                     "неточно). X -- точно по краю 1→2, Y -- перпендикулярно ему", "warn")
        if tool_deg > TOOL_TO_PART_WARN_DEG:
            self.msg(f"Фреза стоит к плоскости детали под {tool_deg:.1f}° -- сильно для торцевой фрезеровки: "
                     "проверьте касания или выровняйте деталь", "warn")
        if self.twist is not None:
            z4 = self.twist.z4
            self.msg(f"Дальний угол на {abs(z4):.2f} мм {'выше' if z4 > 0 else 'ниже'} плоскости трёх точек -- "
                     "поправка Z включена: программа идёт по поверхности через все четыре угла",
                     "warn" if abs(z4) > 1.0 else "info")

    @property
    def tool_to_part_deg(self):
        """Угол оси фрезы к нормали плоскости UCS (как фреза пойдёт по программе)."""
        if self.ucs is None or self.fixed_rpy is None:
            return None
        z = U.rot(*self.ucs[3:6])[:, 2]
        return math.degrees(math.acos(max(-1.0, min(1.0, float(z @ -self._cutter_dir(self.fixed_rpy))))))

    def align_down(self):
        """Довернуть фрезу строго вертикально вниз (по оси фрезы к фланцу) кратчайшим поворотом."""
        self._need_arm()
        if self._check_job is not None:
            raise RuntimeError("идёт проверка")
        pose = self._read_pose()
        d = self._cutter_dir(pose[3:6])
        down = np.array([0.0, 0.0, -1.0])
        ang = math.degrees(math.acos(max(-1.0, min(1.0, float(d @ down)))))
        if ang > ALIGN_MAX_DEG:
            raise RuntimeError(f"фреза от вертикали на {ang:.0f}° -- поверните её ближе на пульте (до {ALIGN_MAX_DEG:g}°) "
                               "или проверьте «Фреза смотрит вниз — взять ось»")
        if ang < 0.02:
            self.msg(f"Фреза уже вертикальна ({ang:.2f}°)")
            return
        axis = np.cross(d, down)
        axis = axis / np.linalg.norm(axis)
        t = math.radians(ang)
        k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
        rot = np.eye(3) + math.sin(t) * k + (1.0 - math.cos(t)) * (k @ k)       # d -> down, в осях базы
        target = U.rpy(rot @ U.rot(*pose[3:6]))
        self._rotate_job(pose, target, f"вертикально вниз (на {ang:.2f}°)", "Фреза уже вертикальна", "align",
                         done="Фреза выровнена вертикально вниз. Кончик мог сместиться -- касание делайте после выравнивания")

    def camera_tilt_vector(self):
        """Остаток привязки камеры (поворот в осях фланца, рад) из последнего скана или None: другая калибровка."""
        d = self._store.get("camera_tilt")
        try:
            from rawshan.calib.to_base import camera_pair
            if not d or d.get("pair_id") != camera_pair()[1]:
                return None
            w = np.asarray(d["w"], float)
        except (ImportError, OSError, RuntimeError, ValueError, KeyError, TypeError):
            return None
        return w if w.shape == (3,) and np.isfinite(w).all() and np.linalg.norm(w) < math.radians(2.) else None

    def remember_camera_tilt(self):
        """Скан измерил наклон камеры -- запомнить для «Параллельно поверхности»."""
        s = self.survey
        if not isinstance(s, SM.ScanSurvey) or s.camera_tilt is None or len(s.poses) < 2:
            return
        try:
            from rawshan.calib.to_base import camera_pair
            pair = camera_pair()[1]
        except (ImportError, OSError, RuntimeError, ValueError, KeyError, TypeError):
            return
        w = L.tilt_vector(s.camera_tilt, s.ucs, s.poses[1][3:6])
        self._store["camera_tilt"] = dict(w=[round(float(v), 8) for v in w], pair_id=pair,
                                          created=time.strftime("%Y-%m-%d %H:%M"))
        self._save_store()

    def turn_flange(self, target, what):
        """Поворот на месте к углам target (до L.MAX_TURN_DEG). Прежние касания сняты при другом угле -- сброс."""
        self._need_arm()
        if self._check_job is not None:
            raise RuntimeError("идёт проверка")
        C.require_frame(self.arm)
        pose = self._read_pose()
        if U.axis_angle_deg(pose, [0., 0., 0., *target]) > L.MAX_TURN_DEG + .1:
            raise RuntimeError(f"Поворот больше {L.MAX_TURN_DEG:g}° не выполняю")
        from rawshan.scan import scan_region as SR
        seed = [float(v) for v in self.arm.read_joint_pose()]
        for r in C.rotate_steps(pose[3:6], target, TILT_STEP_DEG):
            q = self.arm.inverse_kin((*pose[:3], *r), seed, self._tcp())
            if q is None or len(q) != 6 or not np.isfinite(q).all() or np.max(np.abs(np.subtract(q, seed))) > 15.:
                raise RuntimeError("Поворот недоступен: у кинематики нет плавного решения. Измените позу руки")
            pt = SR.ReachPoint(0, 0, 0)
            SR._judge(q, self.limits, pt)
            if pt.status == "bad":
                raise RuntimeError(f"Поворот недоступен. {pt.reason}")
            seed = [float(v) for v in q]
        self._rotate_job(pose, target, what, "Фреза уже параллельна поверхности", "align",
                         done="Фреза повёрнута. Проверяю вторым снимком")
        self._invalidate_ucs()
        self.points, self.point_poses = [None] * 4, [None] * 4
        self.part_axes = None

    def ucs_camera(self):
        self._camera_ucs(50., CAMERA_RISE_MM)
        self.points[2:], self.point_poses[2:] = [None] * 2, [None] * 2

    def ucs_uneven(self, method):
        """Обход углов на неровном листе: наклон -- снимок, высоты углов остаются касаниями, резать -- по карте Z."""
        self._camera_ucs(20., MAX_Z, method)

    def _camera_ucs(self, reach, limit, method="scan"):
        """UCS по двум касаниям и снимку: ноль и высота -- точка 1, направление X -- точка 2, наклон -- камера."""
        s = self.surface_normal
        p1, p2 = self.points[:2]
        q1, q2 = self.point_poses[:2]
        if s is None:
            raise RuntimeError("Сначала снимите поверхность: «Параллельно поверхности»")
        if p1 is None or p2 is None or q1 is None or q2 is None:
            raise RuntimeError("Нужны касания: точка 1 (ноль) и точка 2 (вдоль +X)")
        C.require_orientation(q2, q1[3:6])
        z = np.asarray(s["normal"], float)
        v = np.subtract(p2, p1)
        rise = float(v @ z)
        x = v - z * rise
        if np.linalg.norm(x) < reach:
            raise RuntimeError(f"Точка 2 ближе {reach / 10:g} см к нулю -- отведите её дальше вдоль края")
        if abs(rise) > limit:
            raise RuntimeError(f"Точка 2 на {rise:+.1f} мм от плоскости камеры (до ±{limit:g}). Деталь сдвинули "
                               "после снимка или касание неверное")
        tilt = math.degrees(math.acos(float(np.clip(z @ -self._cutter_dir(q1[3:6]), -1, 1))))
        if tilt > MAX_TOUCH_DEG:
            raise RuntimeError(f"Фреза к поверхности под {tilt:.1f}° (до {MAX_TOUCH_DEG:g}°). Сначала поверните её: "
                               "«Параллельно поверхности»")
        x = x / np.linalg.norm(x)
        self._invalidate_ucs()
        self.ucs = [round(float(a), 4) for a in (*p1, *U.rpy(np.column_stack([x, np.cross(z, x), z])))]
        self.fixed_rpy = [round(float(a), 4) for a in q1[3:6]]
        self.ucs_source, self.surface_method = "camera", method
        self._changed()
        if self.part_axes is not None:
            self.part_axes = dict(self.part_axes, rot=U.rot(*self.ucs[3:6]), turn=None)
        self.msg(f"UCS по камере: ноль в точке 1, X к точке 2, наклон по снимку. Точка 2 на {rise:+.2f} мм от плоскости, "
                 f"фреза под {tilt:.2f}°. Сохраните UCS и снимите карту Z: без неё резать нельзя")

    def _rotate_job(self, pose, target, what, already, kind, done=None):
        """Поворот фрезы на месте к углам фланца target: очередь MoveL по градусу, фланец стоит на месте
        (кончик фрезы при этом смещается -- его длина панели не известна)."""
        arm = self.arm
        tip = self._tip(pose)
        steps = C.rotate_steps(pose[3:6], target, TILT_STEP_DEG)
        from rawshan.scan.scan_region import rotation_diff_deg
        if rotation_diff_deg((0, 0, 0, *pose[3:6]), (0, 0, 0, *target)) < 0.01:
            self.msg(already)
            return
        cmds = [dict(kind="L", to=tuple(round(v, 4) for v in C.flange_pose((*tip, *r), self.tcp_offset)),
                     speed=TILT_MM_S, radius=0.3 if i < len(steps) - 1 else 0.0, line=0)
                for i, r in enumerate(steps)]
        arm.stop()
        arm.wait_until_ready()
        if self.stop_requested():
            return
        S.verify_target(arm, dict(to=pose, approach="исходная поза поворота"))
        self._require_queue_speed()
        seed = list(arm.read_joint_pose()) if hasattr(arm, "read_joint_pose") else [0.0] * 6
        self.job = dict(acc=200.0, cmds=cmds, pauses={}, asked=set(), sent=0, cur=0, start_pose=tuple(pose), seed=seed,
                        t0=time.monotonic(), t_last=0.0, rej_since=None, paused=False, held=False, pause_k=None,
                        prompt="", program="поворот фрезы", lift=0.0, what=kind, done=done)
        self.msg(f"Поворачиваю фрезу {what} ({len(steps)} шагов)")

    def ucs_point(self, n=1):
        n = int(n)
        if n not in (1, 2, 3, 4):
            raise RuntimeError("точка 1, 2, 3 или 4")
        self._need_arm()
        C.require_frame(self.arm)
        if not self.arm.is_motion_done():
            raise RuntimeError("Дождитесь остановки руки перед касанием")
        pose = self._read_pose()
        if not np.isfinite(pose).all():
            raise RuntimeError("Некорректная поза касания")
        self._invalidate_ucs()
        if n == 1:  # starting another part must not inherit the previous far corner
            self.points, self.point_poses = [None] * 4, [None] * 4
            self._corners = None              # программу могли перезалить под тем же именем
        self._record_point(n, pose)

    def _record_point(self, n, pose):
        tip = self._tip(pose)
        self.points[n - 1] = [round(v, 3) for v in tip]
        self.point_poses[n - 1] = [round(v, 4) for v in pose]
        self.touch_seq += 1
        self.msg(f"UCS: точка {n} = ({tip[0]:.1f}, {tip[1]:.1f}, {tip[2]:.1f}) мм")

    def ucs_targets(self):
        """Где снимать точки 2, 3, 4, если сначала открыт G-code: углы прямоугольника резания (+ запас) от нуля
        программы = точки 1. X -- вправо, Y -- вверх по осям «Фреза перпендикулярно детали».
        -> dict(ok, reason, size=[X, Y], pts={2: [x, y], 3: ..., 4: ...}) в мм программы."""
        if not self.program:
            return dict(ok=False, reason="откройте G-code")
        try:
            path = os.path.join(P.folder(), P.clean_name(self.program))
            st = os.stat(path)
            key = (self.program, st.st_ino, st.st_size, st.st_mtime_ns, st.st_ctime_ns)
            if self._corners and self._corners[0] == key:
                return self._corners[1]
            prog, _digest = self._parse()
        except (OSError, P.ProgramError, RuntimeError) as e:
            return dict(ok=False, reason=str(e))
        b = prog.bounds("cut") or prog.bounds()
        (x0, y0, _), (x1, y1, _) = b
        if x0 < -0.5 or y0 < -0.5:
            out = dict(ok=False, reason=f"в программе есть X {x0:.1f} / Y {y0:.1f} < 0: ноль программы не в левом "
                                        "нижнем углу рисунка -- точки 2-4 снимайте вручную")
        elif x1 < 1.0 or y1 < 1.0:
            out = dict(ok=False, reason="программа почти без размера по X или Y -- точки снимайте вручную")
        else:
            X, Y = round(x1 + UCS_CORNER_MARGIN_MM, 1), round(y1 + UCS_CORNER_MARGIN_MM, 1)
            out = dict(ok=True, reason="", size=[X, Y], pts={2: [X, 0.0], 3: [0.0, Y], 4: [X, Y]})
        out["digest"] = _digest
        self._corners = (key, out)
        return out

    def ucs_goto(self, n=2):
        """Подвезти фрезу к углу программы для точки n: отход от детали до UCS_TRAVEL_MM над плоскостью точки 1,
        переезд на этой высоте, остановка в UCS_APPROACH_MM над поверхностью. Ориентация -- как в точке 1.
        Касание -- кнопками джойстика («оси детали», Z−), потом «Запомнить»."""
        n = int(n)
        if n not in (2, 3, 4):
            raise RuntimeError("подвезти можно к точке 2, 3 или 4")
        self._need_arm()
        if self._check_job is not None:
            raise RuntimeError("идёт проверка")
        if self.points[0] is None or self.point_poses[0] is None:
            raise RuntimeError("сначала коснитесь точки 1 (ноль программы)")
        if self.part_axes is None:
            raise RuntimeError("нажмите «Фреза перпендикулярно детали» -- по ней панель знает, где X и Y детали")
        if not self.tool_axis_verified:
            raise RuntimeError("Ось фрезы не взята по касаниям -- подвоз недоступен (по неверной оси стена выглядит "
                               "столом). Снимите три точки вручную и нажмите «Посчитать UCS», потом подвоз заработает")
        t = self.ucs_targets()
        if not t["ok"]:
            raise RuntimeError(t["reason"])
        C.require_frame(self.arm)
        if not self.arm.is_motion_done():
            raise RuntimeError("Дождитесь остановки руки")
        pose = self._read_pose()
        rpy = [float(a) for a in self.point_poses[0][3:6]]
        C.require_orientation(pose, rpy)
        C.require_orientation(pose, self.part_axes["rpy"])
        R = self.jog_axes(pose)
        z = R[:, 2]
        p1 = np.asarray(self.points[0], float)
        tip = np.asarray(self._tip(pose), float)
        h_now = float((tip - p1) @ z)
        if (not np.isfinite(R).all() or not np.isfinite(h_now)
                or float(z @ -self._cutter_dir(rpy)) < math.cos(math.radians(.1))):
            raise RuntimeError("Направление отхода изменилось. Пересчитайте оси детали")
        if self.part_axes["kind"] == "table" and z[2] <= 0:
            raise RuntimeError("Ось +Z стола направлена вниз. Проверьте ориентацию фрезы")
        if self.part_axes["kind"] == "wall" and float(z[:2] @ -p1[:2]) <= 0:
            raise RuntimeError("Ось +Z стены направлена от робота. Проверьте ориентацию фрезы")
        # A previous contact may be above the plane of point 1. Retract from the actual pose.
        h = max(UCS_TRAVEL_MM, h_now + UCS_TRAVEL_MM)
        tx, ty = t["pts"][n]
        target = p1 + R @ np.array([tx, ty, 0.0])
        way = [tip + z * (h - h_now), target + z * h, target + z * UCS_APPROACH_MM]
        speeds = [min(UCS_GOTO_MM_S, 10.0), UCS_GOTO_MM_S, 5.0]
        cmds, prev = [], tip
        for q, sp, stage in zip(way, speeds, ("отход UCS", "перенос UCS", "подвод UCS")):
            if float(np.linalg.norm(q - prev)) < 0.01:
                continue
            cmds.append(dict(kind="L", to=tuple(round(float(v), 4) for v in (*q, *rpy)), speed=sp, radius=0.0, line=0,
                             length=float(np.linalg.norm(q - prev)), approach=stage))
            prev = q
        if not cmds:
            self.msg(f"Фреза уже над точкой {n}")
            return
        arm = self.arm
        seed = list(arm.read_joint_pose()) if hasattr(arm, "read_joint_pose") else [0.0] * 6
        wrist.require_start(seed, self.limits)
        if hasattr(arm, "inverse_kin"):
            for c in cmds:
                q = arm.inverse_kin(c["to"], seed, self._tcp())
                if q is None:
                    raise RuntimeError(f"угол программы для точки {n} вне досягаемости руки -- переставьте робота "
                                       "или деталь, либо снимите точку вручную")
                seed = list(q)
        if not self._long_move_ok(cmds[-1]["to"], f"к точке {n}"):
            return
        C.check_entry(arm, pose, cmds, self.limits, self.vmax, self.space, self.stop_requested)
        arm.stop()
        arm.wait_until_ready()
        if self.stop_requested():
            return
        S.verify_target(arm, dict(to=pose, approach="исходная поза UCS"))
        self._require_queue_speed()
        seed = list(arm.read_joint_pose()) if hasattr(arm, "read_joint_pose") else [0.0] * 6
        self.job = dict(acc=200.0, cmds=cmds, pauses={}, asked=set(), sent=0, cur=0, start_pose=tuple(pose), seed=seed,
                        t0=time.monotonic(), t_last=0.0, rej_since=None, paused=False, held=False, pause_k=None,
                        prompt="", program=f"подвоз к точке {n}", lift=0.0, what="goto",
                        done=f"Фреза над точкой {n} (в {UCS_APPROACH_MM:g} мм от плоскости точки 1). Подведите Z− удержанием в режиме "
                             f"«оси детали» до касания и нажмите «Запомнить точку {n}»")
        self.msg(f"Подвожу фрезу к точке {n}: отход на {h-h_now:.1f} мм по +Z, переезд в угол "
                 f"X {tx:g} Y {ty:g} мм программы, остановка в {UCS_APPROACH_MM:g} мм над плоскостью точки 1")

    def ucs_point_clear(self, n=4):
        n = int(n)
        if n not in (1, 2, 3, 4):
            raise RuntimeError("точка 1, 2, 3 или 4")
        self._invalidate_ucs()
        self.points[n - 1] = None
        self.point_poses[n - 1] = None
        self.msg(f"UCS: точка {n} забыта" + (" -- UCS без поправки по дальнему углу (пересчитайте)" if n == 4 else ""))

    @property
    def guiding(self):
        return bool(self.guide and self.guide.active)

    def surface_setup(self, kind="", size=None, clearance=None, turn=0, grid_wait=12):
        self.guide = SetupGuide(self, kind, size, clearance, turn, grid_wait)

    def surface_plan(self, clearance=20):
        self.guide = SM.ScanGuide(self, clearance) if self.survey.mode == "scan" else Guide(self, clearance)

    def surface_adaptive(self, clearance, count):
        if type(count) is not int or count not in (1, 2, 5, 7):
            raise RuntimeError("Выберите 1, 5 или 7 касаний")
        self.guide = SM.ControlGuide(self, clearance, adaptive=count)

    def surface_control(self, clearance=20):
        self.guide = SM.ControlGuide(self, clearance)

    def surface_rescan(self, clearance):
        if self.survey.mode != "scan" or not 20 <= float(clearance) <= 80:
            raise RuntimeError("Для досъёмки нужен скан Ferret и переход 20–80 мм")
        self.guide = SM.ScanGuide(self, clearance, rescan=True)
        if self.guide.reuse:
            self.survey.reuse.update(reason="", clearance=float(clearance))

    def surface_verify(self, clearance, count):
        if self.survey.mode != "scan" or type(count) is not int or count not in (1, 2, 3):
            raise RuntimeError("Для независимой проверки нужно 1–3 касания после скана")
        self.guide = SM.VerifyGuide(self, clearance, count)

    def surface_setup_start(self, owner=None, kind="", size=None, clearance=None, turn=0, grid_wait=12):
        g = self.guide
        if (not isinstance(g, SetupGuide) or type(turn) is not int or
                type(grid_wait) is not int or type(size) is not int or
                (kind, size, clearance, turn, grid_wait) !=
                (g.surface_kind, g.size, g.clearance, g.axes["turn"], g.grid_wait)):
            raise RuntimeError("Настройки изменились. Пересчитайте маршрут UCS")
        g.start_motion(self, owner)

    def surface_start(self, owner=None):
        # A legacy surface tab must never confirm the first UCS contact.
        if isinstance(self.guide, SetupGuide):
            raise RuntimeError("Подтвердите точку 1 на вкладке настройки UCS")
        if getattr(self.guide, "extension", None):
            raise RuntimeError("Для выезда за UCS подтвердите маршрут расширения")
        if isinstance(self.survey, SM.ScanSurvey):
            self.survey.require_setup()
        self.guide.start_motion(self, owner)

    def surface_extend_start(self, owner=None):
        if not getattr(self.guide, "extension", None):
            raise RuntimeError("Сначала рассчитайте маршрут расширения")
        self._extension_survey()
        self.guide.start_motion(self, owner)

    def surface_step(self, owner=None, step=0):
        self.guide.manual(self, owner, step=float(step))

    def surface_next(self, owner=None):
        self.guide.manual(self, owner)

    def _discard_stale_program_state(self):
        # Replacing a file during a check or exposure must invalidate its results
        # even if the filename in the panel did not change.
        check = self._check_job or self.check
        expected = self.survey.digest if self.survey is not None else check and check.get("digest")
        if not expected or self.ucs_targets().get("digest") == expected:
            return False
        action = "соберите карту Z" if self.survey is not None else "повторите проверку пути"
        reason = f"Программа изменилась или недоступна. Снова откройте G-code и {action}"
        if self.guiding:
            self.stop(reason)
        self._drop_map()
        self._changed()
        self.surface_notice = reason
        self.msg(reason, "warn")
        return True

    def _drop_map(self):
        self.guide = None
        if self.scanning:
            self.scanning[1].set()
            self.scanning = None
        self.survey = None
        self.surface_rev += 1
        self.surface_notice = ""

    def surface_mode(self, mode="", size=3):
        survey = None
        if mode != "fast":
            if self.ucs is None or not self.program:
                raise RuntimeError("Нужны UCS и открытая программа")
            prog, digest = self._parse()
            corners = [U.to_ucs(self.ucs, p) if p else None for p in self.points]
            if mode == "scan":
                survey = SM.ScanSurvey(prog, digest, self.zero, corners, self.ucs, self.fixed_rpy, SM.tip_flange())
                try:
                    self._check_cut_area(prog)
                except C.OutsideCutArea:
                    # Разрешаем только разведку с отдельным подтверждением выезда.
                    lo, hi = survey.path.min(axis=0), survey.path.max(axis=0)
                    try:
                        scan_extension.extend_corners(corners, [*lo, *hi])
                    except ValueError as exc:
                        raise RuntimeError(f"Рез вне четырёх углов UCS. {exc}") from exc
                    survey.outside_ucs = True
                    self.msg("Рез вне UCS. Доступна только съёмка для расширения границ", "warn")
            else:
                self._check_cut_area(prog)
                survey = Survey(mode, size, prog, digest, self.zero, corners)
        self.survey, self.surface_method = survey, mode

    def _extension_survey(self):
        s = self.survey
        if not isinstance(s, SM.ScanSurvey) or self.surface_method != "scan" or self.twist is None:
            raise RuntimeError("Для расширения нужны скан Ferret и четыре угла UCS")
        if (len(self.point_poses) != 4 or any(p is None for p in (*self.point_poses, *self.points))
                or not np.array_equal([U.to_ucs(self.ucs, p) for p in self.points], s.corners)):
            raise RuntimeError("Углы UCS изменились или нет поз касаний. Проверьте настройку")
        if self.tool_to_part_deg > MAX_TOUCH_DEG or abs(self.twist.z4) > MAX_Z:
            raise RuntimeError("Проверьте наклон фрезы и перепад высот перед расширением UCS")
        return s

    def surface_extend(self, clearance):
        """Расчёт следующего прохода без движения. Команда пуска отдельная."""
        s = self._extension_survey()
        if type(clearance) not in (int, float) or not 20 <= clearance <= 80:
            raise RuntimeError("Для расширения нужен переход 20–80 мм")
        if (s.quality.get("placement") or {}).get("extension", {}).get("status") == "rescan":
            self.guide = SM.ScanGuide(self, clearance, rescan=True, extension=True)
        else:
            self.guide = SM.ExtensionGuide(self, clearance)

    def _expanded_frame(self, measured):
        """Расчёт на копии. Никаких изменений рабочих точек, проверок и сохранённых UCS."""
        s = self._extension_survey()
        fit = s.quality["placement"]
        targets = fit["extension"]["targets"]
        if [n for n, _ in measured] != [p["n"] for p in targets] or not measured:
            raise RuntimeError("Неполный набор новых углов")
        trial = copy(self)
        trial.points, trial.point_poses = list(self.points), list(self.point_poses)
        trial.guide = trial.survey = trial.scanning = trial._check_job = None
        trial.msg = lambda *args: None
        for (n, pose), target in zip(measured, targets):
            p = U.to_ucs(self.ucs, pose[:3])
            if (n not in (2, 3, 4) or not np.isfinite(pose).all() or abs(p[2]) > MAX_Z
                    or math.dist(p[:2], target["xy"]) > .2):
                raise RuntimeError("Новое касание за пределами допуска UCS")
            trial._record_point(n, pose)
        trial.ucs_tool()
        if trial.tool_to_part_deg > MAX_TOUCH_DEG or abs(trial.twist.z4) > MAX_Z:
            raise RuntimeError("Проверьте наклон фрезы и перепад высот новых углов")
        trial.zero = [*fit["target"], self.zero[2]]
        prog, digest = self._parse()
        if digest != s.digest:
            raise RuntimeError("Файл программы изменён. Повторите скан")
        C.require_cut_area(prog, trial.zero, trial.twist)
        corners = [U.to_ucs(trial.ucs, p) for p in trial.points]
        trial.survey = SM.ScanSurvey(prog, digest, trial.zero, corners, trial.ucs, trial.fixed_rpy, s.tip)
        return trial

    def surface_expand(self, x=None, y=None):
        """Принятие новой рамки и нуля XY только после последнего отхода. Рука стоит."""
        s = self._extension_survey()
        fit, _ = s.extension("confirm")
        if (not s.extension_pending or any(type(v) not in (int, float) for v in (x, y))
                or [x, y] != fit["target"]):
            raise RuntimeError("Подтвердите именно предложенный ноль XY и новые углы")
        measured, pose = s.extension_pending
        trial = self._expanded_frame(measured)
        current = self._working_pose()
        s.require_return(self, current, expected=pose)
        if self.stop_requested():
            raise RuntimeError("Запрошен СТОП")
        self.points, self.point_poses, self.touch_seq = trial.points, trial.point_poses, trial.touch_seq
        self.ucs, self.ucs_name, self.twist = trial.ucs, "", trial.twist
        self.fixed_rpy, self.part_axes, self.axes_rev = trial.fixed_rpy, trial.part_axes, trial.axes_rev
        self.zero, self.survey = trial.zero, trial.survey
        self.msg(f"UCS расширена. Ноль X {x:.3f}, Y {y:.3f} мм, смещение Z сохранено. "
                 "Пересчитываю исходные кадры. Движение не запускается")
        # Сравниваем дрейф во время пересчёта с позой в момент подтверждения.
        self._reuse_scan(s, current)

    def _reuse_scan(self, source, pose):
        """Пересчёт без доступа к камере и руке. Публикация только в управляющем потоке."""
        blank = self.survey
        blank.reuse = dict(frames=0, added=0, reason="", pending=True)
        cancel, result = threading.Event(), Future()

        def worker():
            try:
                result.set_result(scan_reuse.rebuild(blank, source, pose, cancel))
            except Exception as exc:
                result.set_exception(exc)

        thread = threading.Thread(target=worker, daemon=True, name="mill-ferret-reproject")
        self.scanning = pose, cancel, result
        self._scan_deadline = time.monotonic() + 60
        self._capture_thread = thread
        thread.start()

    def _plan_reuse(self):
        s = self.survey
        if s.quality["can_rescan"]:
            try:
                self.surface_rescan(s.reuse["clearance"])
            except RuntimeError as exc:
                s.reuse["reason"] = str(exc)
                self.msg(f"Досъёмка не подготовлена. {exc}", "warn")

    def _reuse_tick(self, pose, cancel, result):
        blank = self.survey
        try:
            if (self.stop_requested() or cancel.is_set() or not self.arm.is_motion_done()
                    or math.dist(pose[:3], self.pose[:3]) > .1 or U.axis_angle_deg(pose, self.pose) > .1):
                raise RuntimeError("Поза изменилась во время пересчёта")
            if time.monotonic() > self._scan_deadline:
                raise RuntimeError("Истекло время пересчёта кадров")
            if not result.done():
                return
            new = result.result()
            new.require_return(self, self._working_pose())
            if self.stop_requested() or self._parse()[1] != new.digest:
                raise RuntimeError("Пересчёт отменён или программа изменилась")
        except Exception as exc:
            cancel.set()
            self.surface_notice = f"Кадры не перенесены. {exc}. Снимите новый скан"
            blank.reuse = dict(frames=0, added=0, reason=self.surface_notice)
            self.msg(self.surface_notice, "warn")
        else:
            self.survey = new
            self.msg(f"В новой UCS пересчитано кадров Ferret — {new.views}. " +
                     (new.error or "Проверьте карту Z перед применением"), "warn" if new.error else "info")
        self.scanning = None
        self.surface_rev += 1
        if self.survey is not blank:
            self._plan_reuse()

    def surface_shift(self, x=None, y=None):
        """Подтвердить только предложенную пару. Чтение состояния руки, без команд движения."""
        s = self.survey
        if not isinstance(s, SM.ScanSurvey) or self.surface_method != "scan":
            raise RuntimeError("Сначала выполните скан Ferret")
        proposal = s.quality.get("placement") or {}
        if (s.quality["state"] != "blocked" or proposal.get("status") != "offer" or
                s.candidate is not None or s.grid is not None or self.twist is None or
                any(type(v) not in (int, float) for v in (x, y)) or [x, y] != proposal.get("target")):
            raise RuntimeError("Нет подтверждённого предложения для этого нуля XY")
        prog, digest = self._parse()
        if digest != s.digest:
            raise RuntimeError("Файл программы изменён. Повторите скан")
        s.require_return(self, self._scan_pose())
        corners = [U.to_ucs(self.ucs, p) if p else None for p in self.points]
        if not all(p is not None for p in corners) or not np.array_equal(corners, s.corners):
            raise RuntimeError("Изменились углы UCS. Повторите скан")
        zero = [*proposal["target"], self.zero[2]]
        C.require_cut_area(prog, zero, self.twist)
        # Создаём пустой скан до изменения состояния. При любой ошибке исходные
        # координаты и измерения остаются доступны. Проверка требует новой карты.
        pending = SM.ScanSurvey(prog, digest, zero, corners, self.ucs, self.fixed_rpy, s.tip)
        if self.stop_requested():
            raise RuntimeError("Запрошен СТОП")
        self.zero, self.survey = zero, pending
        self.msg(f"Ноль программы X {zero[0]:.3f}, Y {zero[1]:.3f} мм в UCS. Z сохранён. "
                 "Рука не перемещалась. Снимите новую карту Z и проверьте путь")

    def surface_touch(self):
        self.survey.touch(U.to_ucs(self.ucs, self._tip(self._working_pose())))

    def surface_undo(self):
        self.survey.undo()

    def surface_apply(self, reset_z=0):
        if self.survey.candidate is None:
            raise RuntimeError(self.survey.error or "Сначала закончите измерения")
        self._working_pose()
        if isinstance(self.survey, SM.ScanSurvey):
            self.survey.require_setup()
            if self.survey.need_verify:
                raise RuntimeError("После одного касания сначала проверьте высоту в 3 точках")
        if self.zero[2] != 0 and reset_z != 1:
            raise RuntimeError("Подтвердите ноль Z по карте. Ноль XY останется прежним")
        self.zero = [*self.zero[:2], 0.]
        self.survey.grid = self.survey.candidate
        self.msg("Карта Z применена. Проверьте путь и выполните прогон в воздухе")

    def surface_anchor(self, n=0, u=-1, v=-1, pixels=None):
        if self.survey.shot is None:
            raise RuntimeError("Сначала снимите кадр Ferret")
        s = self.survey
        if s.shot.blocked:
            raise RuntimeError(s.shot.blocked)
        if s.mark_mode:
            from rawshan.processes.milling import surface_camera as cam
            if (not isinstance(pixels, list) or len(pixels) != 3 or
                    not all(isinstance(q, list) and len(q) == 2 and all(type(v) is int for v in q) for q in pixels)):
                raise RuntimeError("Укажите по порядку метки 1, 2, 3 на одном снимке")
            fit = cam.local_transform(s.shot, pixels, s.corners, s.shot_origin)
            s.add_view(cam.registered(s.shot, fit, s.shot_origin), registered=True)
            s.registration = fit
            self.msg(f"Ferret привязана по трём меткам для этой карты. Невязка {fit[2]:.2f} мм")
        else:
            s.add_view(s.shot, (n, u, v))

    def surface_scan(self, marks=False):
        from rawshan.processes.milling import surface_camera
        survey = self.survey
        if self._capture_thread is not None:
            self._capture_thread.join(timeout=.01)
            if self._capture_thread.is_alive():
                raise RuntimeError("Предыдущая съёмка Ferret ещё завершается. Дождитесь освобождения камеры")
        self.capture_error = ""
        if survey.mode == "scan":
            self._scan_capture(survey)
            return
        if survey.mode != "auto" or not survey.missing:
            raise RuntimeError("Для новой съёмки начните автоматический режим заново")
        pose, ucs = tuple(self._working_pose()), list(self.ucs)
        if survey.views and marks:
            raise RuntimeError("Для смены привязки начните карту заново")
        survey.mark_mode = survey.registration is not None or marks is True
        local = survey.mark_mode
        cancel, result = threading.Event(), Future()

        def worker():
            try:
                fallback = ""
                if local:
                    shot = surface_camera.capture(ucs, pose, cancel, raw=True)
                    if survey.registration is not None:
                        shot = surface_camera.registered(shot, survey.registration, U.to_ucs(ucs, pose[:3]))
                else:
                    try:
                        shot = surface_camera.capture(ucs, pose, cancel)
                    except surface_camera.CalibrationError as exc:
                        if survey.views or cancel.is_set():
                            raise
                        # Only a new survey may change registration method. No new motion.
                        fallback = f"Привязка по одной точке недоступна. {exc}"
                        shot = surface_camera.capture(ucs, pose, cancel, raw=True)
                result.set_result((shot, fallback))
            except Exception as exc:
                result.set_exception(exc)

        thread = threading.Thread(target=worker, daemon=True, name="mill-ferret")
        thread.start()
        self._capture_thread = thread
        self.scanning = pose, cancel, result
        self._scan_deadline = time.monotonic() + 30
        survey.shot = None

    def _scan_tick(self):
        pose, cancel, result = self.scanning
        if getattr(self.survey, "reuse", None) and self.survey.reuse.get("pending"):
            return self._reuse_tick(pose, cancel, result)
        try:
            C.require_orientation(self.pose, pose[3:6])
            if (self.stop_requested() or not self.arm.is_motion_done() or
                    math.dist(pose[:3], self.pose[:3]) > .1):
                raise RuntimeError("Рука сместилась во время съёмки")
            if time.monotonic() > self._scan_deadline:
                raise RuntimeError("Ferret не завершила съёмку за 30 с. Кадр отменён, проверьте соединение и SDK")
            if not result.done():
                return
            if self.survey.mode == "scan":
                latest = self._scan_pose()
                C.require_orientation(latest, pose[3:6])
                if math.dist(pose[:3], latest[:3]) > .1:
                    raise RuntimeError("Рука сместилась во время съёмки")
            else:
                self._working_pose()
            try:
                payload = result.result()
            except Exception as exc:
                raise RuntimeError(f"Ferret. {exc}") from exc
            if self.survey.mode == "scan":
                source, draft = payload
                if (source is not self.survey or cancel.is_set() or self.stop_requested()
                        or (self.guiding and not self.guide.alive())):
                    raise RuntimeError("Скан остановлен. Кадр отброшен")
                self.survey.accept_draft(draft)
                shot = draft.shots[-1]
                if shot.blocked:
                    self.msg(f"Скан: кадр {self.survey.views - 1} без глубины ({shot.blocked}) -- пропущен", "warn")
            else:
                shot, fallback = payload
                if self.survey.views:
                    self.survey.add_view(shot)
                else:
                    if fallback:
                        self.survey.mark_mode = True
                    self.surface_notice = shot.blocked or fallback
                    if self.surface_notice:
                        self.msg(self.surface_notice, "warn")
                    self.survey.shot = shot
                    self.survey.shot_origin = U.to_ucs(self.ucs, pose[:3])
        except RuntimeError as exc:
            cancel.set()
            self.capture_error = self.surface_notice = str(exc)
            self.msg(self.surface_notice, "warn")
        self.scanning = None
        self.surface_rev += 1

    def _scan_pose(self):
        """Поза для скана камерой: рука стоит, кадры базы; камеру можно наклонить к ориентации фрезы
        до SM.TILT_MAX_DEG (против засвета). Карта всё равно считается под ориентацию фрезы из UCS."""
        C.require_frame(self.arm)
        if not self.arm.is_motion_done():
            raise RuntimeError("Рука ещё движется")
        pose = self._read_pose()
        if self.fixed_rpy is not None and U.axis_angle_deg(pose, (0, 0, 0, *self.fixed_rpy)) > SM.TILT_MAX_DEG:
            raise RuntimeError(f"Камера наклонена к ориентации фрезы больше чем на {SM.TILT_MAX_DEG:g}°")
        return pose

    def _scan_capture(self, survey):
        from rawshan.processes.milling import surface_camera
        if survey.candidate is not None or survey.grid is not None:
            raise RuntimeError("Карта уже посчитана. Для нового скана нажмите «Начать заново»")
        if survey.views and not self.guiding:
            raise RuntimeError("Кадр 0 уже снят. Рассчитайте обход или начните заново")
        survey.require_setup()
        pose, ucs = tuple(self._scan_pose()), list(self.ucs)
        cancel, result = threading.Event(), Future()

        # Project, archive and merge away from the controller loop. A late
        # result cannot change the live survey or send a movement.
        draft = survey.capture_draft()

        def worker():
            try:
                shot = surface_camera.capture(ucs, pose, cancel)
                if cancel.is_set():
                    return
                draft.add_shot(shot, list(pose), cancel=cancel)
                if not cancel.is_set():
                    result.set_result((survey, draft))
            except Exception as exc:
                result.set_exception(exc)

        thread = threading.Thread(target=worker, daemon=True, name="mill-ferret-scan")
        thread.start()
        self._capture_thread = thread
        self.scanning = pose, cancel, result
        self._scan_deadline = time.monotonic() + 30

    def _zcorr(self, digest=None):
        if self.surface_method == "fast":
            if self.ucs_source == "camera":
                raise RuntimeError("Наклон UCS снят камерой. Сначала карта Z: «Поверхность Z» → «Скан камерой»")
            return self.twist
        if not self.survey or not self.survey.grid:
            raise RuntimeError("На вкладке «Поверхность» завершите и примените карту Z")
        if digest is not None and digest != self.survey.digest:
            raise RuntimeError("Программа изменилась. Соберите карту Z заново")
        if isinstance(self.survey, SM.ScanSurvey):
            self.survey.require_setup()
        return self.survey.grid

    def ucs_save(self, ucs=""):
        name = str(ucs).strip()
        if not _UCS_NAME.match(name):
            raise RuntimeError("имя UCS: буквы, цифры, пробел, _ - (до 40)")
        if self.ucs is None:
            raise RuntimeError("UCS не задан")
        self._store["ucs"][name] = dict(pose=self.ucs, points=list(self.points), zero=self.zero, fixed_rpy=self.fixed_rpy,
                                        point_poses=list(self.point_poses), tool_axis=list(self.tool_axis),
                                        surface_method=self.surface_method, source=self.ucs_source,
                                        twist=None if self.twist is None else self.twist.to_dict(),
                                        created=time.strftime("%Y-%m-%d %H:%M"))
        self._save_store()
        self.ucs_name = name
        self.msg(f"UCS «{name}» сохранён")

    def ucs_load(self, ucs=""):
        name = str(ucs)
        d = self._store["ucs"].get(name)
        if d is None:
            raise RuntimeError(f"нет UCS «{name}»")
        if not d.get("fixed_rpy"):
            raise RuntimeError(f"UCS «{name}» снят старым способом (по трём точкам, с длиной фрезы) -- снимите его "
                               "заново: «Настройка UCS»")
        if "tool_axis" in d and not np.allclose(d["tool_axis"], self.tool_axis):
            raise RuntimeError("Ось фрезы изменилась после сохранения UCS. Снимите точки заново")
        self._invalidate_ucs()
        try:
            twist = T.Twist.from_dict(d.get("twist"))
        except T.TwistError as e:
            raise RuntimeError(str(e)) from e
        if len(d.get("points", [])) > 3 and d["points"][3] and twist is None and d.get("source") != "camera":
            raise RuntimeError("Для точки 4 нет поправки. Снимите точки заново")
        self.part_axes = None
        self.ucs, self.ucs_name = list(d["pose"]), str(name)
        pts = [list(p) if p else None for p in d.get("points", [])]
        self.points = (pts + [None] * 4)[:4]
        self.zero = list(d.get("zero", [0.0, 0.0, 0.0]))
        self.fixed_rpy = list(d["fixed_rpy"])
        self.point_poses = list(d.get("point_poses", [None] * 4))
        self.twist = twist
        self.ucs_source = "camera" if d.get("source") == "camera" else "touch"
        if d.get("surface_method") in ("fast", "precise", "scan"):
            self.surface_method = d["surface_method"]
        self._changed()
        self.msg(f"UCS «{name}» загружен (от {d.get('created', '?')}). Проверьте: поводите руку -- "
                 "координаты в UCS должны совпасть с деталью")

    def ucs_delete(self, ucs=""):
        name = str(ucs)
        if self._store["ucs"].pop(name, None) is None:
            raise RuntimeError(f"нет UCS «{name}»")
        self._save_store()
        if self.ucs_name == name:
            self.ucs_name = ""
        self.msg(f"UCS «{name}» удалён из списка")

    def zero_xy(self):
        self._set_zero_here(xy_only=True)

    def zero_here(self, x=None, y=None, z=None):
        self._set_zero_here(expected=(x, y, z))

    def _set_zero_here(self, *, xy_only=False, expected=None):
        if self.ucs is None:
            raise RuntimeError("сначала UCS")
        self._need_arm()
        u = U.to_ucs(self.ucs, self._tip(self._working_pose()))
        corr = self.twist if self.surface_method == "fast" else getattr(self.survey, "grid", None)
        if xy_only:
            u[2] = 0.0
        else:
            if corr is not None:
                if self.survey and not corr.inside(*u[:2]):
                    raise RuntimeError("Точка вне карты Z")
                u[2] -= corr.dz(u[0], u[1])
            if any(v is None or not abs(v - actual) <= 0.05 for v, actual in zip(expected, u)):
                raise RuntimeError("Подтвердите текущие XYZ заново. Для нуля по поверхности выберите «XY здесь»")
        self._drop_map()
        self.zero = [round(v, 3) for v in u]
        self._changed()
        self.msg("Ноль программы: X {:.1f}, Y {:.1f}, Z {:.1f} мм в UCS".format(*self.zero))

    def zero_reset(self):
        self._drop_map()
        self.zero = [0.0, 0.0, 0.0]
        self._changed()
        self.msg("Ноль программы — начало UCS (точка 1)")

    def open_program(self, program=""):
        name = str(program)
        if name:
            try:
                P.clean_name(name)
            except P.ProgramError as e:
                raise RuntimeError(str(e))
        if name != self.program:
            self._drop_map()
            self._corners = None
            self.program = name
            self._changed()

    def _parse(self):
        try:
            prog, digest = P.parse_saved(self.program)
        except P.ProgramError as e:
            raise RuntimeError(str(e))
        if not prog.ok:
            raise RuntimeError(f"в программе ошибки ({len(prog.errors)}), первая -- строка {prog.errors[0][0]}: "
                               f"{prog.errors[0][1]}")
        if not prog.moves:
            raise RuntimeError("в программе нет перемещений")
        return prog, digest

    # --- «Проверить»: вся траектория через кинематику контроллера, рука стоит ---------------------------

    def _check_cut_area(self, prog):
        if self.twist is not None:
            C.require_cut_area(prog, self.zero, self.twist)

    def start_check(self):
        if self.ucs is None:
            raise RuntimeError("сначала задайте UCS детали")
        if not self.program:
            raise RuntimeError("откройте программу")
        self._need_arm()
        self.check_cancel(quiet=True)
        self.check = self._confirm = None
        preparing = time.monotonic()
        prog, digest = self._parse()
        correction = self._zcorr(digest)
        self._check_cut_area(prog)
        arm = self.arm
        pose = self._working_pose()
        rpy = self._tool_rpy(pose)
        rapid = self.limits_run["rapid"]
        route, marks, step = C.checked_route(prog, self.ucs, self.zero, rpy, self._tip(pose), rapid, correction)
        tcp = self._tcp()
        start = (*self._tip(pose), *pose[3:6])
        joints = tuple(arm.read_joint_pose())
        progress = dict(phase="route")
        timing = dict(ik_calls=0, ik_s=0.0, ticks=0)
        if hasattr(arm, "ik_channel"):
            timing["ik_channel"] = arm.ik_channel()
        # The monotonic clock in some Windows builds steps in ~15.6 ms increments.
        # Only diagnostics use this timer. Keep watchdog and scheduling clocks unchanged.
        measure = getattr(time, "perf_counter", time.monotonic)
        ik_times = []
        # 2026-12-18: на Windows один запрос IK к контроллеру ~13-15 мс -- проверка 8327 точек шла 134 с (Mac 22 с).
        # Модель E10-L (elfin_kinematics) считает ~1600 IK/с; контроллер сверяет каждую CHECK_VERIFY_EVERY-ю точку
        # и любую, где модель решения не нашла. Расхождение больше CHECK_MODEL_TOL_DEG -- дальше только контроллер.
        # 2026-12-24: рука откалибрована на заводе и отличается от модели на ~0,45° -- на каждой сверке J3 «прыгал», 315
        # ложных красных точек. Между сверками к модели прибавляется поправка последней сверки, как в потоке.
        model = dict(calls=0, verified=0, worst=0.0, full=False, reason="")
        shift = [None]
        timing["model"] = model

        def solve(p, seed):
            # A single generator advance can call IK twice (first pose or
            # a J6 fallback). Never queue another request after a STOP.
            if self.stop_requested():
                raise RuntimeError("Запрошен СТОП")
            model["calls"] += 1
            q_model = None
            if not model["full"]:
                try:
                    nominal = seed if shift[0] is None else np.subtract(seed, shift[0])
                    q_model = KIN.ik(tuple(float(v) for v in p), nominal, tcp, limits=self.limits)
                    q_model = None if q_model is None else np.asarray(q_model, float)
                except Exception:          # noqa: BLE001 -- модель не справилась: решает контроллер
                    q_model = None
                if self.stop_requested():
                    raise RuntimeError("Запрошен СТОП")
                if q_model is not None and (len(q_model) != 6 or not np.isfinite(q_model).all()):
                    q_model = None
                if q_model is not None and (model["calls"] - 1) % CHECK_VERIFY_EVERY and shift[0] is not None:
                    return tuple(float(v) for v in q_model + shift[0])
            t = measure()
            solution = arm.inverse_kin(p, seed, tcp)
            seconds = measure() - t
            ik_times.append(seconds * 1000)
            timing["ik_s"] += seconds
            timing["ik_calls"] += 1
            if solution is not None and (len(solution) != 6 or not np.isfinite(solution).all()):
                raise RuntimeError("Некорректные углы контроллера при проверке")
            if q_model is not None:
                if solution is None:
                    model.update(full=True, reason="контроллер не нашёл решения там, где модель нашла")
                else:
                    d = max(abs(a - b) for a, b in zip(q_model, solution))
                    model["verified"] += 1
                    model["worst"] = round(max(model["worst"], d), 4)
                    shift[0] = np.subtract(solution, q_model)
                    if d > CHECK_MODEL_TOL_DEG:
                        model.update(full=True, reason=f"модель расходится с контроллером на {d:.2f}°")
            return solution

        job = wrist.check(route, solve, start, joints,
                          self.limits, self.vmax, self.space, rapid, step, progress)
        t0 = time.monotonic()
        timing["prepare_s"] = round(t0 - preparing, 3)
        self._check_job = dict(job=job, progress=progress, digest=digest, marks=marks, done=0, total=0,
                               t0=t0, timing=timing, ik_times=ik_times, next_live=0., program=self.program,
                               points=len(route), min_z=C.minimum_z(prog, self.zero))
        self.check = None
        self.msg(f"Проверяю «{self.program}»: {len(route)} точек, шаг {step:.0f} мм, моделью E10-L, контроллер "
                 f"сверяет каждую {CHECK_VERIFY_EVERY}-ю (рука не двигается)")

    def check_cancel(self, quiet=False):
        if self._check_job is not None:
            self._check_job = None
            if not quiet:
                self.msg("Проверка остановлена")

    def _check_tick(self):
        j = self._check_job
        j["timing"]["ticks"] += 1
        t_end = min(time.monotonic() + CHECK_TICK_BUDGET_S, j["next_live"])
        try:
            for _ in range(CHECK_CALLS_PER_TICK):
                if self.stop_requested():
                    self.check_cancel(quiet=True)
                    return
                j["done"], j["total"] = next(j["job"])
                if time.monotonic() >= t_end:
                    break
        except StopIteration as stop:
            if not self.stop_requested() and not self._discard_stale_program_state():
                self._check_job = None
                self._finish_check(j, stop.value)
            else:
                self.check_cancel(quiet=True)
        except Exception as e:   # noqa: BLE001 -- сбой расчёта не авария руки: она не движется
            self._check_job = None
            self.msg(f"Проверка прервана: {e}", "warn")

    def _finish_check(self, j, rep):
        sts = rep.get("statuses", [])
        counts = dict(ok=0, warn=0, bad=0)
        marks = []
        for (line, p), (st, _why) in zip(j["marks"], sts):
            counts[st] = counts.get(st, 0) + 1
            if st != "ok" and len(marks) < MAX_MARKS:
                marks.append([*p, st, line])
        unchecked = len(j["marks"]) - len(sts)
        timing = j["timing"]
        if j["ik_times"]:
            p50, p95, peak = np.percentile(j["ik_times"], (50, 95, 100))
            timing.update(ik_p50_ms=round(float(p50), 3), ik_p95_ms=round(float(p95), 3),
                          ik_max_ms=round(float(peak), 3))
        timing["ik_s"] = round(timing["ik_s"], 3)
        self.check = dict(program=j["program"], digest=j["digest"], j6=rep.get("j6"), min_z=j["min_z"], timing=timing,
                          worst=rep["worst"], counts=counts, issues=rep["issues"][:12],
                          n_issues=len(rep["issues"]), marks=marks, calls=rep.get("calls", 0),
                          seconds=round(time.monotonic() - j["t0"], 1), unchecked=max(0, unchecked))
        text = {"ok": "все точки в порядке", "warn": f"жёлтых {counts['warn']} (близко к пределу)",
                "bad": f"красных {counts['bad']}, жёлтых {counts['warn']} -- запускать нельзя"}[rep["worst"]]
        self.msg(f"Проверка «{j['program']}»: {text}", "info" if rep["worst"] == "ok" else "warn")
        mod = timing.get("model") or {}
        if mod.get("full"):
            self.msg(f"Проверка: {mod['reason']} -- остаток пути проверен только контроллером (медленнее)", "warn")
        elif mod.get("verified"):
            self.msg(f"Проверка: {self.check['seconds']:g} с, модель сверена с контроллером в {mod['verified']} "
                     f"точках, расхождение до {mod['worst']:.3f}°")
        best = (rep.get("j6") or {}).get("best")
        if best:
            kind = "выборочная оценка" if best.get("estimated") else "расчёт"
            self.msg(f"J6: {kind} другого оборота, запас {best['margin']:.1f}° по пути. "
                     "Положение руки и допуск не изменены", "warn")
        for st, t in rep["issues"][:5]:
            self.msg(("Красное: " if st == "bad" else "Жёлтое: ") + t, "warn")

    # --- запуск: очередь MoveL / MoveC (stream.py) ----------------------------------------------------

    def _long_move_ok(self, target, where, action=()) -> bool:
        """Первый ход дальше LONG_MOVE_MM -- только со второго нажатия в течение CONFIRM_WINDOW_S."""
        dist = float(np.linalg.norm(np.subtract(target[:3], self._read_pose()[:3])))
        c = self._confirm
        key = (where, tuple(target), action, self._speed_pct)
        if dist > LONG_MOVE_MM and not (c and time.monotonic() < c[0] and c[1] == key):
            self._confirm = (time.monotonic() + CONFIRM_WINDOW_S, key)
            self.msg(f"Рука уедет на {dist / 10:.0f} см {where}. Проверьте, что путь свободен, и нажмите кнопку "
                     f"ещё раз в течение {CONFIRM_WINDOW_S:.0f} с", "warn")
            return False
        self._confirm = None
        return True

    def _plan_args(self, pose, from_line=0, lift=0., spindle_on=None):
        lim = self.limits_run
        return dict(ucs=self.ucs, zero=self.zero, rpy=self._tool_rpy(pose), tcp=self.tcp_offset,
                    current_tip=self._tip(pose), lift_mm=lift, max_feed=lim["feed"], rapid=lim["rapid"],
                    blend=lim.get("blend", S.BLEND_MM), merge_tol=lim.get("merge", S.MERGE_TOL_MM),
                    zcorr=self._zcorr(self.check["digest"]), from_line=from_line, spindle_on=spindle_on)

    def tuning_input(self, period_ms):
        if (self.job or self.guide or self.scanning or self._check_job or not self.pose or
                not self.check or self.check.get("unchecked") or self.check["worst"] == "bad" or
                self.check["program"] != self.program or self._store.get("mode") != "servo"):
            raise RuntimeError("Выберите поток, завершите обход и проверьте программу")
        return (self.program, self.check["digest"], self._plan_args(self.pose),
                tuple(self.pose), self.limits_run["acc"], self._speed_pct, period_ms)

    def _servo_stages(self, cmds, pauses, pose, acc, pct, dt):
        return SV.chunks(cmds, pauses, pose, acc, pct, playback_dt=dt)

    def run(self, lift=0.0, force=0, from_line=0, period_ms=None, servo_fast=False):
        servo = self._store.get("mode") == "servo"
        if type(servo_fast) is not bool:
            raise RuntimeError("Некорректный выбор расчёта ServoEsJ")
        if servo_fast and (not servo or period_ms != 10 or force):
            raise RuntimeError("Ускоренный расчёт требует ServoEsJ 10 мс и проверки без красных точек")
        if period_ms is not None and (not servo or period_ms not in SV.PERIODS_MS):
            raise RuntimeError("Период 10, 20 или 40 мс доступен только для ServoEsJ")
        dt = SV.DT_S if period_ms is None else period_ms / 1000.
        lift = float(lift)
        line_number = float(from_line)
        if not line_number.is_integer() or line_number < 0:
            raise RuntimeError("номер строки должен быть целым числом от нуля")
        from_line = int(line_number)
        if not 0.0 <= lift <= 100.0:
            raise RuntimeError("подъём для прогона в воздухе: 0…100 мм")
        if self.job is not None:
            # a second program would replace the running one while its commands are still in the controller
            raise RuntimeError("программа уже идёт -- сначала «Стоп»")
        if self.ucs is None:
            raise RuntimeError("сначала задайте UCS детали")
        if not self.program:
            raise RuntimeError("откройте программу")
        c = self.check
        if c is None or c.get("program") != self.program:
            raise RuntimeError("сначала «Проверить» (после любой смены UCS, нуля, инструмента или программы)")
        if c.get("unchecked") and c["worst"] != "bad":
            raise RuntimeError("Проверка не завершена. Проверьте программу заново")
        if c["worst"] == "bad":
            if not (force and lift > 0):
                raise RuntimeError("проверка нашла красные точки -- «Старт» нельзя (прогон в воздухе -- с подтверждением)")
            self.msg(f"Прогон в воздухе НЕСМОТРЯ на красные точки проверки ({c['counts']['bad']}): если контроллер "
                     "встанет -- проверка была права. Рука на «СТОП»", "warn")
        self._need_arm()
        if self._check_job is not None:
            raise RuntimeError("идёт проверка")
        prog, digest = self._parse()
        if digest != c["digest"]:
            self._changed()
            raise RuntimeError("Файл программы изменён. Нажмите «Проверить» заново")
        self._check_cut_area(prog)
        if lift > 0 and C.minimum_z(prog, self.zero) + lift <= 0:
            raise RuntimeError("Прогон в воздухе достигает поверхности. Проверьте ноль Z, глубину и подъём")
        spindle_on = None
        if from_line:
            if not any(m.line >= from_line for m in prog.moves):
                raise RuntimeError(f"после строки {from_line} в программе нет перемещений")
            before = [e for e in prog.events if e.kind == "spindle" and e.line < from_line]
            spindle_on = before[-1].value if before and before[-1].start else None   # on (rpm may be 0 = unknown)
        arm = self.arm
        pose = self._working_pose()
        checked_j6 = ((c.get("j6") or {}).get("current") or {}).get("start")
        if checked_j6 is not None and not abs(arm.read_joint_pose()[5] - checked_j6) < 180:
            self._changed()
            raise RuntimeError("Изменился оборот J6. Проверьте программу заново")
        lim = self._store["limits"]
        cmds, pauses = S.build(prog, **self._plan_args(pose, from_line, lift, spindle_on))
        if not cmds:
            raise RuntimeError("в программе нет перемещений")
        far = max((c["to"] for c in cmds[:3] if c.get("approach")),
                  key=lambda p: math.dist(p[:3], pose[:3]), default=cmds[0]["to"])
        action = (digest, lift, force, from_line, self._store.get("mode"), dt, servo_fast)
        if not self._long_move_ok(far, "к началу программы", action):
            return
        C.check_entry(arm, pose, cmds, self.limits, self.vmax, self.space, self.stop_requested)
        if servo:
            if not all(hasattr(arm, name) for name in ("servo_prepare", "servo_begin", "servo_can_push", "servo_push")):
                raise RuntimeError("эта рука не умеет поток (ServoEsJ) -- режим «очередь»")
            chunks = self._servo_stages(cmds, pauses, pose, lim["acc"], self._speed_pct, dt)
            if not chunks:
                raise RuntimeError("в программе нет перемещений")
        arm.stop()
        arm.wait_until_ready()
        if self.stop_requested():
            return
        S.verify_target(arm, dict(to=pose, approach="исходная поза"))
        if servo:
            if not self._set_override(100):
                self._ovr_pending = self._speed_pct
                raise RuntimeError("Не удалось выставить скорость потока. Запуск отменён")
            self.last_servo_error = None
        else:
            self._require_queue_speed()
        seed = list(arm.read_joint_pose()) if hasattr(arm, "read_joint_pose") else [0.0] * 6
        self.job = dict(acc=lim["acc"], cmds=cmds, pauses=pauses, asked=set(), sent=0, cur=0, start_pose=tuple(pose), seed=seed,
                        t0=time.monotonic(), t_last=0.0, rej_since=None, paused=False, held=False, pause_k=None,
                        prompt="", program=self.program, lift=lift, from_line=from_line,
                        plan=None if servo else _plan_times(cmds, lim["acc"]), t_move=0.0, t_tick=time.monotonic())
        if servo:
            self.job["servo"] = dict(chunks=chunks, dt=dt, ci=0, joints=[], k_ik=0, k_push=0, started=None, t_read=0.0,
                                     servo_fast=servo_fast, min_buffer_points=None,
                                     seed=list(seed), jump=SV.jump_limits(self.vmax), pct=self._speed_pct)
        self._trace_begin()
        self.resume_at = None
        n_arc = sum(1 for c in cmds if c["kind"] == "C")
        what = f"Прогон в воздухе (+{lift:.0f} мм)" if lift else "Фрезеровка"
        if from_line:
            what += f" со строки {from_line}"
        if servo:
            tot = sum(c["seconds"] for c in self.job["servo"]["chunks"])
            schedule = "ускоренный" if servo_fast else "обычный"
            what += (f" ПОТОКОМ (ServoEsJ, {dt*1000:g} мс, {schedule} расчёт, "
                     f"{len(self.job['servo']['chunks'])} кусков, по расчёту {tot / 60:.1f} мин)")
        effective_pct = self._speed_pct * SV.DT_S / dt
        self.msg(f"{what}: «{self.program}», {len(cmds)} команд ({len(cmds) - n_arc} прямых, {n_arc} дуг), "
                 f"скорость {effective_pct:g}%. Z: {self._z_source()}. СТОП -- красная кнопка. Сначала отход по +Z "
                 "детали и переход к первой точке")

    def _walk_done(self):
        """После обхода: вернуть скорость ползунка и закрыть камеру скана (USB свободен)."""
        if self._walk_ovr:
            self._walk_ovr = False
            self._ovr_pending = self._speed_pct     # применится, когда рука встанет (как после потока)
        if not self.scanning and not self.guiding:
            from rawshan.processes.milling import surface_camera
            if surface_camera.session_open() or surface_camera._session["keep"]:
                surface_camera.session_end()

    def _z_source(self):
        """Для сообщения при запуске: по чему берётся высота поверхности."""
        if self.surface_method == "fast":
            return "плоскость UCS по касаниям (карта не используется)"
        s = self.survey
        if s is not None and s.mode == "scan":
            r = getattr(s, "result", None) or {}
            n = r.get("control", 0)
            return (f"карта скана камерой, контрольных касаний {n}" if n else
                    "карта скана камерой без контрольных касаний")
        return "карта Z по касаниям"

    def pause(self):
        s = self.job
        if s is None:
            raise RuntimeError("программа не идёт")
        if s["held"] or s["paused"]:
            return
        if s.get("servo"):                        # поток GrpInterrupt не держит -- стоп, продолжить со строки
            self.stop("пауза в режиме потока")
            return
        self.arm.hold()                           # GrpInterrupt: тормозит на траектории, очередь сохраняется
        s.update(held=True, prompt="пауза -- «Продолжить»")
        self.msg("Пауза: рука остановлена на траектории")

    def resume(self):
        s = self.job
        if s is None:
            raise RuntimeError("программа не идёт")
        if s["held"]:
            self.arm.resume()                     # GrpContinue: дальше по той же очереди
            s.update(held=False)
        if s["paused"] and s["pause_k"] is not None:
            if not s.get("servo"):
                try:
                    S.verify_queue_position(s, self.arm, "перед продолжением")
                except RuntimeError as exc:
                    self.abort(str(exc))
                    raise
            s["asked"].add(s["pause_k"])
        s.update(paused=False, pause_k=None, prompt="")

    def abort(self, reason):
        """A fault leaves the last reached command uncertain, regardless of motion mode."""
        if self.job:
            job = self.job
            self._changed()
            try:
                self.stop(reason, remember=False)
            finally:
                # Diagnostics must never delay the stop or mask the original exception.
                if job.get("servo"):
                    self._servo_failure(reason, job)
        else:
            self.stop(reason)

    def stop(self, reason="", *, remember=True):
        """СТОП: рука встаёт, очередь контроллера очищается (GrpStop), программа снимается."""
        if self.scanning:
            self.scanning[1].set()
            self.scanning = None
            self.surface_rev += 1
            self.surface_notice = "Съёмка отменена"
            if getattr(self.survey, "reuse", None) and self.survey.reuse.get("pending"):
                self.survey.reuse = None
                self.surface_notice = "Пересчёт отменён. Карта не применена"
        if isinstance(self.survey, SM.ScanSurvey) and self.survey.extension_pending is not None:
            self.survey.abort_scan("Расширение отменено. Исходная UCS сохранена")
            self.surface_rev += 1
        if self.guide:
            if isinstance(self.guide, (SM.ScanGuide, SM.ExtensionGuide)) and self.guide.active and self.survey.views:
                detail = reason or "Получена команда СТОП"
                self.survey.abort_scan("Обход прерван. " + detail)
                self.survey.quality["interrupted"] = dict(
                    phase=self.guide.phase, label=self.guide.label, reason=detail,
                    heartbeat_age_s=round(time.monotonic() - self.guide.last_seen, 3))
            self.guide = None
            self.surface_rev += 1
            self.surface_notice = reason or "Обход отменён. Для продолжения пересчитайте маршрут"
        self.check_cancel(quiet=True)
        try:
            if self.arm is not None:
                self.arm.stop()
        except Exception:
            self._trace_end(reason or "stop failed")
            self.job = None
            self._confirm = None
            raise
        self._trace_end(reason or "stop")
        was = self.job is not None
        if was and self.job.get("servo"):
            self._ovr_pending = self._speed_pct
        try:
            if not remember:
                self.resume_at = None
            elif was:
                self._remember_stop(self.job)
        except Exception:
            # the resume line is a convenience; the emergency path must never fail on it
            self.resume_at = None
        finally:
            self.job = None
        self._confirm = None
        self.msg("СТОП" + (f": {reason}" if reason else ": рука остановлена") +
                 (" -- программа прервана" if was else "") +
                 (f". Продолжить можно со строки {self.resume_at['line']}" if was and self.resume_at else ""),
                 "warn" if was or reason else "info")

    def _remember_stop(self, job):
        """Строка, с которой продолжать: команда, которую рука выполняла (её начало ещё не дорезано);
        пока рука в подходе (команды без строки программы) -- первая строка программы после него."""
        cmds = job.get("cmds") or []
        if not cmds:
            return
        k = min(int(job.get("cur") or 0), len(cmds) - 1)
        line = next((c.get("line0", c["line"]) for c in cmds[k:] if c.get("line")), job.get("from_line") or 0)
        if not line:
            return                                  # nothing of the program has been reached yet
        self.resume_at = dict(program=job.get("program", ""), line=int(line), lift=job.get("lift", 0.0))

    def _require_queue_speed(self):
        if not self._set_override(self._speed_pct):
            raise RuntimeError(f"Контроллер не подтвердил скорость {self._speed_pct}%. Движение отменено")

    def _stream_tick(self, s: dict) -> bool:
        """Подкладывает команды в очередь контроллера (до STREAM_AHEAD после текущей), у паузы (M3 / M0)
        ждёт «Продолжить»; True -- всё отправлено и рука стоит."""
        arm = self.arm
        now = time.monotonic()
        cmds, n = s["cmds"], len(s["cmds"])
        cid = arm.current_cmd_id()
        idle = arm.is_motion_done()
        if cid > 0:
            s["cur"] = cid - 1
        elif idle and now - s["t_last"] > 0.5:
            s["cur"] = s["sent"]
        if s["held"] or s["paused"]:
            return False
        if self.stop_requested() or not S.queue_ready(s, arm, idle, now):
            return False
        if self._ovr_pending is not None and idle:
            self._require_queue_speed()
        limit = next((k for k in sorted(s["pauses"]) if k >= s["sent"] and k not in s["asked"]), n)
        if s["sent"] == limit < n and idle and now - s["t_last"] > 0.5:
            s.update(paused=True, pause_k=limit, prompt=s["pauses"][limit])
            self.msg(s["pauses"][limit], "warn")
            return False
        sent0 = s["sent"]
        while s["sent"] < limit and s["sent"] - s["cur"] < STREAM_AHEAD:
            k = s["sent"]
            c = cmds[k]
            if self.stop_requested() or not S.dwell_ready(s, c, idle, sent0, now):
                return False
            if c["kind"] == "C":
                start = cmds[k - 1]["to"] if k > 0 else s["start_pose"]
                ret = arm.queue_arc(start, c["via"], c["to"], c["speed"], s["acc"], c["radius"], k + 1)
            else:
                ret = arm.queue_line(c["to"], s["seed"], c["speed"], s["acc"], c["radius"], k + 1)
            if ret != 0:                          # очередь полна -- подложу позже; рука стоит -- это не очередь
                s["rej_since"] = s["rej_since"] if s["rej_since"] is not None else now
                if idle and now - s["rej_since"] > 1.5:
                    raise RuntimeError(f"контроллер не принял команду {k + 1} (строка {c['line']}): код {ret} "
                                       f"{arm.error_text(ret)}")
                break
            self._record("queued", command=k, line=c["line"])
            s.update(rej_since=None, sent=k + 1, t_last=time.monotonic())
            if c.get("approach"):
                s["await_pose"] = True
                return False
            if c.get("post_dwell_s"):
                return False
        return s["sent"] >= n and idle and now - s["t_last"] > 0.5

    def _servo_failure(self, reason, job=None, *, servo_fast=False):
        code = re.search(r"code=(\d+)", reason)
        info = dict(reason=reason, time=time.strftime("%Y-%m-%d %H:%M:%S"),
                    program=self.program, phase="preflight", started=False, servo_fast=servo_fast,
                    code=int(code[1]) if code else None)
        if job:
            sv = job["servo"]
            info.update(period_ms=round(sv["dt"] * 1000), chunk=sv["ci"]+1, solved=sv["k_ik"], accepted=sv["k_push"],
                        started=sv["started"] is not None, phase=sv.get("operation", "ik"),
                        state_before=sv.get("feedback"), ik_per_s=sv.get("ik_per_s"),
                        servo_fast=sv.get("servo_fast", False), min_buffer_points=sv.get("min_buffer_points"))
            info.update(sv.get("rejection", {}))
            info["ik"] = self._servo_stats(sv)
        self.last_servo_error = info

    @staticmethod
    def _servo_target(sv, n):
        return min(n, sv["k_push"] + int(SV.AHEAD_S / sv["dt"]) + SV.BATCH)

    @property
    def calculation_pending(self):
        if self._check_job is not None:
            return True
        sv = self.job and self.job.get("servo")
        if not sv or self.job["paused"] or sv["ci"] >= len(sv["chunks"]):
            return False
        n = len(sv["chunks"][sv["ci"]]["poses"])
        return sv["k_ik"] < self._servo_target(sv, n)

    @property
    def servo_fast_pending(self):
        """Only skip the service sleep when the next tick can actually calculate more poses."""
        job = self.job
        sv = job and job.get("servo")
        if (not sv or not sv.get("servo_fast") or sv["dt"] != SV.DT_S or job.get("held")
                or self.stop_requested() or not self.calculation_pending):
            return False
        pause = sv["chunks"][sv["ci"]]["pause_k"]
        return pause is None or pause in job["asked"]

    @staticmethod
    def _servo_stats(sv):
        stats = sv.get("ik_stats")
        if not stats:
            return None
        result = dict(stats, mean_ms=round(sv["ik_ms"] / stats["requests"], 2) if stats["requests"] else None)
        if stats.get("full_calls") and sv["full_ms"] > 0:
            result["full_per_s"] = round(stats["full_calls"] * 1000 / sv["full_ms"], 1)
        return result

    def _servo_ik(self, sv, pose, seed, tcp):
        """One controller request. Do not retry a rejected anchor or issue another RPC after STOP."""
        if self.stop_requested():
            return None
        measure = getattr(time, "perf_counter", time.monotonic)
        start = measure()
        try:
            return self.arm.inverse_kin(tuple(float(v) for v in pose), seed, tcp)
        finally:
            ms = (measure() - start) * 1000
            stats = sv["ik_stats"]
            stats["requests"] += 1
            sv["ik_ms"] += ms
            stats["max_ms"] = max(stats["max_ms"], round(ms, 2))
            if stats["mode"] == "full" and stats["reason"]:
                stats["full_calls"] += 1
                sv["full_ms"] += ms

    def _servo_full(self, sv, reason):
        stats = sv["ik_stats"]
        if stats["mode"] == "full":
            return
        stats.update(mode="full", reason=reason, at=sv["k_raw"], full_calls=0)
        sv["full_ms"] = 0.
        self._record("ik_fallback", chunk=sv["ci"], ik=self._servo_stats(sv))
        self.msg(f"Поток, участок {sv['ci'] + 1}, точка {sv['k_raw']}. {reason}. "
                 "Дальше расчёт контроллером в каждой точке", "warn")

    def _servo_solve(self, s, sv, ch, n):
        """Keep a bounded lookahead and validate the actual sampled motion, including lift and resume."""
        arm = self.arm
        if not sv.get("k_raw"):
            sv["filter"] = SV.JointFilter()
            sv["last_wire"] = None
            sv["d_prev"] = None
            sv["filter_note"] = ""
            sv["ik_stats"] = dict(mode="sampled" if SV.IK_EVERY > 1 else "full",
                                  stride=SV.IK_EVERY, requests=0, interpolated=0, max_ms=0., reason="")
            sv["ik_ms"] = 0.
            sv["k_raw"] = 0
            self._working_pose()
            S.verify_target(arm, dict(to=ch["poses"][0], approach="начало участка ServoEsJ"))
            sv["seed"] = list(arm.read_joint_pose())
            sv["initial_joints"] = tuple(sv["seed"])
            sv["calc_start"] = time.monotonic()
        # суставы наперёд
        want = self._servo_target(sv, n)
        t_end = time.monotonic() + SV.IK_BUDGET_S
        tcp = self._tcp()
        filt = sv["filter"]
        want = min(n, want + filt.half)
        def accept(k, q, q_nom):
            line = s["cmds"][min(int(ch["cmd"][k]), len(s["cmds"]) - 1)]["line"]
            if q is None:
                raise RuntimeError(f"поток: точка вне досягаемости руки (строка {line})")
            if len(q) != 6 or not np.isfinite(q).all() or not np.isfinite(sv["seed"]).all():
                raise RuntimeError(f"Некорректные углы ServoEsJ (строка {line})")
            point = SR.ReachPoint(k, 0, 0)
            SR._judge(q, self.limits, point)
            SR._judge_space(ch["poses"][k], self.space, point)
            if point.status == "bad":
                raise RuntimeError(f"ServoEsJ, строка {line}, точка {k}: {point.reason}")
            delta = np.abs(np.subtract(q, sv["seed"]))
            if not k and max(delta) > 0.5:
                raise RuntimeError("Начальные углы ServoEsJ не совпадают с текущими")
            if not k:
                sv["ik_stats"]["start_delta_deg"] = round(float(max(delta)), 5)
                # Первая точка -- ровно фактические углы: IK от позы с округлением 0,001 давал 0,01-0,02° --
                # толчок на старте участка (2026-12-18).
                q = tuple(float(v) for v in sv["initial_joints"])
                delta = np.zeros(6)
            # Apply the same conservative adjacent-point jump check in both modes.
            rate = delta / SV.DT_S
            if k > 0 and (rate > sv["jump"]).any():
                j = int(np.argmax(rate / sv["jump"]))
                raise RuntimeError(f"поток: сустав J{j + 1} -- {rate[j]:.0f} °/с между точками (строка {line}): "
                                   "рядом сингулярность или смена решения -- не еду")
            if q_nom is None and filt.ok:
                try:
                    q_nom = KIN.ik(tuple(float(v) for v in ch["poses"][k]), q, tcp, limits=self.limits)
                    if np.shape(q_nom) != (6,) or not np.isfinite(q_nom).all():
                        q_nom = None
                except Exception:                         # noqa: BLE001 -- без фильтра, как раньше
                    q_nom = None
            filt.add(q, q_nom)
            if not filt.ok and not sv.get("filter_note"):
                sv["filter_note"] = filt.reason
                self._servo_full(sv, filt.reason)
                self.msg(f"Поток: фильтр углов выключен ({filt.reason}) -- углы контроллера как есть", "warn")
            sv["seed"] = list(q)
            sv["k_raw"] += 1
            if q_nom is not None and filt.ok:
                sv["d_prev"] = np.subtract(q, q_nom)

        while sv["k_raw"] < want and time.monotonic() < t_end:
            if self.stop_requested():
                return
            k = sv["k_raw"]
            block = None
            if k > 0 and sv["ik_stats"]["mode"] == "sampled" and filt.ok and sv["d_prev"] is not None:
                block = self._servo_sampled(ch, k, min(n - 1, k + SV.IK_EVERY - 1), tcp, sv)
                if self.stop_requested():
                    return
            if block is not None:
                for i, (q, q_nom) in enumerate(block):
                    accept(k + i, q, q_nom)
                sv["ik_stats"]["interpolated"] += len(block) - 1
                continue
            q = self._servo_ik(sv, ch["poses"][k], sv["seed"], tcp)
            if self.stop_requested():
                return
            accept(k, q, None)
        ready = filt.take(final=sv["k_raw"] >= n)
        # Check the final angles at the precision actually sent by servo_esj_points.
        for index, values in enumerate(ready, sv["k_ik"]):
            wire = [round(v, 4) for v in values]
            pt = SR.ReachPoint(index, 0, 0)
            SR._judge(wire, self.limits, pt)
            prev = sv["last_wire"]
            if not np.isfinite(wire).all() or pt.status == "bad":
                raise RuntimeError(f"ServoEsJ после фильтра, точка {index}: {pt.reason or 'некорректные углы'}")
            if prev is not None and (np.abs(np.subtract(wire, prev)) > sv["jump"] * SV.DT_S).any():
                raise RuntimeError(f"Превышение скорости сустава ServoEsJ после фильтра, точка {index}")
            sv["last_wire"] = wire
        sv["joints"].extend(ready)
        sv["k_ik"] += len(ready)

    def _servo_sampled(self, ch, k0, k1, tcp, sv):
        """Точки k0..k1: углы -- модель E10-L, поправка контроллера (контроллер минус модель) замерена в k1 и
        линейно от прежней. 2026-12-18: на Windows IK контроллера ~20 мс -- поток 47 точек/с при нужных 100.
        -> [(углы, модель)] или None (модель не решила или поправка скачет больше IK_SAMPLE_JUMP_DEG)."""
        seed = list(sv["seed"])
        nom = []
        for k in range(k0, k1 + 1):
            if self.stop_requested():
                return None
            try:
                q = KIN.ik(tuple(float(v) for v in ch["poses"][k]), seed, tcp, limits=self.limits)
            except Exception:                              # noqa: BLE001 -- модель не справилась
                q = None
            if q is None or np.shape(q) != (6,) or not np.isfinite(q).all():
                self._servo_full(sv, f"Модель E10-L не решила точку {k}")
                return None
            nom.append(np.asarray(q, float))
            seed = list(q)
        qc = self._servo_ik(sv, ch["poses"][k1], list(nom[-1] + sv["d_prev"]), tcp)
        if self.stop_requested():
            return None
        if qc is None or np.shape(qc) != (6,) or not np.isfinite(qc).all():
            raise RuntimeError(f"ServoEsJ. Контроллер не подтвердил опорную точку {k1}")
        d0, d1 = np.asarray(sv["d_prev"], float), np.asarray(qc, float) - nom[-1]
        m = len(nom)
        # Last and partial blocks may have fewer than IK_EVERY intervals.
        # Validate before accepting any interpolated pose, not after filter shutdown.
        limit = min(SV.IK_SAMPLE_JUMP_DEG, m * SV.FILTER_STEP_DEG)
        jump = float(np.abs(d1 - d0).max())
        if np.abs(d1).max() > SV.FILTER_MAX_DEG:
            self._servo_full(sv, f"Поправка E10-L в точке {k1} больше {SV.FILTER_MAX_DEG:g}°")
            return None
        if jump >= limit:
            self._servo_full(sv, f"Изменение поправки E10-L до точки {k1} {jump:.4f}° при границе {limit:g}°")
            return None
        return [(tuple(float(v) for v in q + d0 + (d1 - d0) * (i + 1) / m), tuple(float(v) for v in q))
                for i, q in enumerate(nom)]

    def _servo_tick(self, s: dict) -> bool:
        """Поток (servo.py): суставы -- IK контроллера на AHEAD_S вперёд, пачками в ServoEsJ; кусок за куском,
        перед куском с просьбой (M3 / M0) -- ждёт «Продолжить». True -- всё пройдено и рука стоит."""
        arm, sv = self.arm, s["servo"]
        dt = sv["dt"]
        if s["paused"] or self.stop_requested():
            return False
        ch = sv["chunks"][sv["ci"]]
        n = len(ch["poses"])
        if sv["started"] is None and ch["pause_k"] is not None and ch["pause_k"] not in s["asked"]:
            if arm.is_motion_done():
                s.update(paused=True, pause_k=ch["pause_k"], prompt=s["pauses"][ch["pause_k"]])
                self.msg(s["pauses"][ch["pause_k"]], "warn")
            return False
        sv["operation"] = "ik"
        self._servo_solve(s, sv, ch, n)
        if self.stop_requested():
            return False
        now = time.monotonic()
        prefill = min(n, SV.prefill_points(dt))
        # The average from the sampled warm-up is obsolete after an IK fallback.
        # Eight full RPCs alone already exceeding the period leave no budget for
        # Push or status reads. Do not feed a long chunk until it runs dry.
        stats = sv.get("ik_stats") or {}
        calls = stats.get("full_calls", 0)
        # A fallback may begin between Init and Start. Wait for the same eight
        # replies (or the entire chunk) before trusting the rate at either gate.
        running = sv["started"] is not None
        remaining = n - sv["k_ik"]
        measuring = "full_calls" in stats and calls < 8 and remaining > 0
        needs_rate = remaining > (prefill if running else 0)
        # A fully buffered approach cannot prove sustained capacity for the cut.
        if not running and not remaining and n >= SV.BATCH:
            needs_rate = any(len(c["poses"]) > SV.prefill_points(dt) for c in sv["chunks"][sv["ci"]+1:])
        if (sv.get("prepared") is not None and needs_rate and calls >= 8
                and sv["full_ms"] >= calls * dt * 1000):
            rate = calls * 1000 / sv["full_ms"]
            why = "Дозагрузка остановлена" if running else "Участок не запущен." + SV.rate_hint(rate, dt)
            raise RuntimeError(f"После перехода на полный расчёт ServoEsJ контроллер выдаёт {rate:.1f} "
                               f"ответов/с при необходимых более {1/dt:g}. {stats['reason']}. {why}")
        if sv.get("prepared") is None:
            if sv["k_ik"] < prefill or measuring:
                return False
            # A long chunk needs sustained IK while the controller consumes one point per dt.
            elapsed = now - sv["calc_start"]
            sv["ik_per_s"] = round(sv["k_ik"] / elapsed, 1) if elapsed > 0 else None
            self._record("ik_ready", chunk=sv["ci"], ik=self._servo_stats(sv), ik_per_s=sv["ik_per_s"])
            rate = sv["k_ik"] / elapsed if elapsed > 0 else math.inf
            if calls >= 8 and sv["full_ms"] > 0:
                rate = min(rate, calls * 1000 / sv["full_ms"])
            if needs_rate and rate <= 1/dt:
                why = " Для следующих участков не хватит скорости." if sv["k_ik"] == n else ""
                stats = self._servo_stats(sv)
                if stats and stats["reason"]:
                    why += f" Каждую точку считает контроллер ({stats['reason']})."
                raise RuntimeError(f"Расчёт ServoEsJ слишком медленный ({rate:.1f} точек/с, "
                                   f"нужно больше {1/dt:g}). Участок не запущен." + why + SV.rate_hint(rate, dt))
            sv["operation"] = "InitServoEsJ"
            arm.servo_prepare()
            sv["prepared"] = now = time.monotonic()
        sv["operation"] = "running" if running else "prefill"
        if not running and now - sv["prepared"] > 5.0:
            raise RuntimeError("ServoEsJ: за 5 с буфер не подготовлен")
        if running:
            # The controller may already be consuming the buffer during the Start RPC.
            # Only tighten the fast path deadline. Keep pacing and completion relative to its ACK.
            origin = sv["start_request"] if sv.get("servo_fast") else sv["started"]
            budget = sv["k_push"] * dt
            elapsed = now - sv["started"]
            if elapsed > ch["seconds"] + 10:
                raise RuntimeError("ServoEsJ: нет подтверждения завершения участка")
            if sv["k_push"] < n and now - origin >= budget:
                raise RuntimeError("ServoEsJ: закончился расчётный запас точек, дальнейшая отправка отменена")
        # Never launch an empty controller buffer. Limit the lead and discard acknowledged points.
        ahead = sv["k_push"] * dt - (elapsed if running else 0.0)
        # A status round trip plus a push per tiny fragment can consume all the IK time.
        # Coalesce while there is lead. Flush the tail and any low-buffer fragment.
        batch = sv.get("batch", SV.BATCH)
        m = min(batch, len(sv["joints"]))
        batch_ready = m == batch or sv["k_ik"] == n or ahead <= (batch * dt if dt <= .02 else min(.25, batch * dt))
        if (m and batch_ready and (running or sv["k_push"] < prefill) and ahead < SV.AHEAD_S
                and now - sv["t_read"] >= SV.READ_EVERY_S):
            sv["operation"] = "ReadServoEsJState"
            read_at = time.monotonic()
            ready = arm.servo_can_push(m)
            sv["t_read"] = time.monotonic()
            state = sv["feedback"] = getattr(arm, "servo_state_before", None)
            self._record("buffer", chunk=sv["ci"], feedback=state, sent=sv["k_push"],
                         latency_s=sv["t_read"]-read_at, ready=ready)
            if running and sv["t_read"] - origin >= budget:
                raise RuntimeError("ServoEsJ: за время опроса закончился запас точек")
            if state and len(state) == 3 and getattr(arm, "servo_count_verified", False):
                index = int(state[1])
                if running:
                    # Use only acknowledged counters during consumption, excluding initial prefill.
                    pending = int(state[2]) - index
                    minimum = sv.get("min_buffer_points")
                    if minimum is None or pending < minimum:
                        sv["min_buffer_points"] = pending
                    if sv.get("servo_fast") and pending <= 0:
                        raise RuntimeError("ServoEsJ: нет подтверждённого запаса точек")
                if not running and index:
                    raise RuntimeError("ServoEsJ: индекс изменился до старта")
                if running and index >= sv["k_push"]:
                    raise RuntimeError("ServoEsJ: контроллер исчерпал запас точек")
            if ready and not self.stop_requested():
                sv["operation"] = "PushServoEsJ"
                try:
                    sent_at = time.monotonic()
                    arm.servo_push(sv["joints"][:m])
                except RuntimeError as e:
                    # Only shrink a rejected initial packet. The next tick checks nCount again.
                    k = sv["k_push"]
                    if (k or m <= 1 or "PushServoEsJ failed: code=20007" not in str(e)
                            or not getattr(arm, "servo_count_verified", False)):
                        cmd = s["cmds"][int(ch["cmd"][k])]
                        stage = cmd.get("approach") or f"строка {cmd['line']}"
                        sv["rejection"] = dict(stage=stage, first_index=k, size=m, chunk_points=n,
                                               first_joints=sv["joints"][0], last_joints=sv["joints"][m-1])
                        raise RuntimeError(f"{e}. Участок {sv['ci']+1} ({stage}), индексы {k}…{k+m-1}, "
                                           f"точек в пакете {m}, ранее подтверждено на участке {k}") from e
                    sv["batch"] = m // 2
                    self.msg(f"Поток: контроллер не принял пачку из {m} точек (20007) -- шлю по {sv['batch']}",
                             "warn")
                    return False
                if not sv["k_push"]:
                    sv["first_push_at"] = time.monotonic()
                    sv["first_batch"] = m
                sv["last_push_at"] = time.monotonic()
                if self.trace and not self.trace.closed:
                    k = sv["k_push"]
                    self._record("push", chunk=sv["ci"], first=k, latency_s=sv["last_push_at"]-sent_at,
                                 joints=[[round(float(v), 4) for v in q] for q in sv["joints"][:m]],
                                 commands=ch["cmd"][k:k+m].copy())
                sv["k_push"] += m
                del sv["joints"][:m]
                if running and sv.get("servo_fast") and sv["last_push_at"] - origin >= budget:
                    # An ACK does not tell us when the controller actually accepted the points.
                    # Never retry this packet or infer an accurate resume line after a late response.
                    raise RuntimeError("Поздний ответ PushServoEsJ. Непрерывность потока не подтверждена")
        if not running:
            if sv["k_push"] < prefill or measuring or self.stop_requested():
                return False
            sv["operation"] = "verify"
            # Verify the last preloaded batch as well, even for one-packet segments.
            # A legacy controller with just nState cannot confirm a count.
            if sv.get("feedback") and len(sv["feedback"]) == 3 and getattr(arm, "servo_count_verified", False):
                if time.monotonic() - sv["t_read"] < SV.READ_EVERY_S:
                    return False
                arm.servo_can_push(1)
                sv["t_read"] = time.monotonic()
                sv["feedback"] = arm.servo_state_before
                index, count = map(int, sv["feedback"][1:])
                if index == 0 and count < sv["k_push"]:
                    return False       # последняя пачка ещё не учтена; ожидание ограничивает servo_can_push
                if (index, count) != (0, sv["k_push"]):
                    raise RuntimeError("ServoEsJ: контроллер не подтвердил заполнение буфера до старта")
            sent_after_first = sv["k_push"] - sv["first_batch"]
            if (sv["k_push"] < n and sent_after_first and
                    sv["last_push_at"] - sv["first_push_at"] >= sent_after_first * dt):
                raise RuntimeError("Передача ServoEsJ медленнее расхода точек. Участок не запущен")
            C.require_frame(arm)
            S.verify_target(arm, dict(to=ch["poses"][0], approach="перед стартом ServoEsJ"))
            if self.stop_requested():
                return False
            current = arm.read_joint_pose()
            if not np.isfinite(current).all() or max(np.abs(np.subtract(current, sv["initial_joints"]))) > 0.5:
                raise RuntimeError("Суставы сдвинулись до старта ServoEsJ")
            if self.stop_requested():
                return False
            if time.monotonic() - sv["prepared"] > 5.0:
                raise RuntimeError("ServoEsJ: истекло время проверки буфера перед стартом")
            sv["operation"] = "StartServoEsJ"
            if sv.get("servo_fast"):
                sv["start_request"] = time.monotonic()
            arm.servo_begin(dt, SV.LOOKAHEAD_S)
            sv["started"] = time.monotonic()
            self._record("start", chunk=sv["ci"], period_s=dt, ik_per_s=sv.get("ik_per_s"),
                         servo_fast=sv.get("servo_fast", False))
            if (sv.get("servo_fast") and sv["k_push"] < n
                    and sv["started"] - sv["start_request"] >= sv["k_push"] * dt):
                raise RuntimeError("Поздний ответ StartServoEsJ. Непрерывность потока не подтверждена")
            sv["operation"] = "running"
            return False
        i = min(int((now - sv["started"]) / dt), sv["k_push"] - 1, n - 1)
        s["cur"] = int(ch["cmd"][max(i, 0)])
        # кусок пройден
        if sv["k_push"] >= n and now - sv["started"] > ch["seconds"] + 0.3 and arm.is_motion_done():
            end = s["cmds"][int(ch["cmd"][-1])]
            stage = end.get("approach") or "конец участка ServoEsJ"
            target = tuple(float(v) for v in ch["poses"][-1])
            err, turn = S.target_error(arm, target)
            if not (err <= S.TARGET_TOL_MM and turn <= 0.1):
                # Длинная рука после остановки ещё качается (2026-12-18: ±0,3 мм) -- дать успокоиться.
                t0 = sv.setdefault("settle_t0", now)
                if now - t0 < SV.SETTLE_MAX_S:
                    return False
                if end.get("approach") and err <= SV.SETTLE_FIX_MM and turn <= 0.1:
                    self._servo_fix(arm, target, stage, err)
                S.verify_target(arm, dict(to=target, approach=stage))
            sv.pop("settle_t0", None)
            arm.stop()                                    # выйти из ServoEsJ (как servo_try.py) ...
            arm.wait_until_ready()                        # ... и дождаться StandBy: следующий кусок / MoveL
            if ch["pause_k"] is not None:
                s["asked"].discard(ch["pause_k"])
            self._record("end", chunk=sv["ci"], ik=self._servo_stats(sv))
            sv.update(ci=sv["ci"] + 1, joints=[], k_ik=0, k_raw=0, k_push=0, started=None, prepared=None,
                      feedback=None, ik_per_s=None, ik_stats=None, filter=None, operation="ik")
            if sv["ci"] >= len(sv["chunks"]):
                self._set_override(self._speed_pct)
                return True
        return False

    def _servo_fix(self, arm, target, stage, err):
        """Этап подхода в воздухе не дошёл на доли мм: выйти из ServoEsJ и довести MoveL до точки этапа."""
        arm.stop()
        arm.wait_until_ready()
        if self.stop_requested():
            raise RuntimeError("Остановлено при доводке этапа подхода")
        arm.move_to_pose(target, speed_mm_s=10.0, acc_mm_s2=200.0, radius_mm=0.0)
        deadline = time.monotonic() + 3.0
        time.sleep(0.05)
        while not arm.is_motion_done():
            if self.stop_requested() or time.monotonic() > deadline:
                raise RuntimeError(f"Доводка этапа «{stage}» не завершилась")
            time.sleep(0.02)
        time.sleep(0.2)
        self.msg(f"Этап «{stage}»: рука не дошла {err:.2f} мм после ServoEsJ -- доведена MoveL", "warn")

    def _servo_remaining(self, s: dict) -> dict:
        sv = s["servo"]
        left = sum(c["seconds"] for c in sv["chunks"][sv["ci"] + 1:])
        if sv["ci"] < len(sv["chunks"]):
            ch = sv["chunks"][sv["ci"]]
            run = 0.0 if sv["started"] is None else time.monotonic() - sv["started"]
            left += max(0.0, ch["seconds"] - run)
        total = sum(c["seconds"] for c in sv["chunks"]) or 1.0
        phase = ("pause" if s["paused"] else "running" if sv["started"] is not None
                 else "prefill" if sv.get("prepared") is not None else "ik")
        stream = dict(period_ms=round(sv["dt"]*1000), chunk=sv["ci"] + 1, chunks=len(sv["chunks"]), phase=phase,
                      points=len(sv["chunks"][sv["ci"]]["poses"]), solved=sv["k_ik"], accepted=sv["k_push"],
                      ik_per_s=sv.get("ik_per_s"), ik=self._servo_stats(sv), filter_reason=getattr(sv.get("filter"), "reason", ""),
                      servo_fast=sv.get("servo_fast", False), min_buffer_points=sv.get("min_buffer_points"))
        return dict(remaining_s=round(left), plan_pct=round(100.0 * (1 - left / total), 1), slow=None,
                    servo=stream)

    def _done_text(self, job):
        if job.get("done"):
            return job["done"]
        return ("Прогон в воздухе завершён" if job.get("lift") else "Программа выполнена") + \
            f": «{job.get('program')}» за {time.monotonic() - job['t0']:.0f} с. Выключите шпиндель"

    def set_speed(self, pct=30):
        pct = int(max(1, min(100, float(pct))))
        self._speed_pct = pct
        if self.job is not None and self.job.get("servo"):
            self.msg(f"Скорость {pct}% -- в режиме потока со следующего запуска (кусок уже рассчитан)")
            return
        if self.arm is not None:
            self._set_override(pct)

    def _set_override(self, pct, quiet=False) -> bool:
        """Override скорости контроллера. Сразу после остановки контроллер его не принимает (код 20018,
        2026-12-03): тогда он ждёт и повторяется, когда рука стоит."""
        arm = self.arm
        if arm is None or not hasattr(arm, "cps"):
            self._ovr_pending = None
            return True
        n = arm.cps.HRIF_SetOverride(arm.box_id, arm.rbt_id, pct / 100.0)
        if n == 0:
            if self._ovr_pending is not None and not quiet:
                self.msg(f"Скорость {pct}% применена")
            self._ovr_pending = None
            return True
        if self._ovr_pending is None and not quiet:
            self.msg(f"скорость {pct}% пока не применилась (код {n}) -- повторю, когда рука встанет", "warn")
        self._ovr_pending = pct
        return False

    # --- такт ----------------------------------------------------------------------------------------

    def tick(self, *, jogging=False):
        """Из цикла сервиса (~20 раз в секунду): поза, очередь запуска, шаги проверки. Ошибка очереди --
        рука останавливается, программа снимается, причина -- в сообщениях."""
        if self.arm is None:
            return
        try:
            if self.job and self.trace and not self.trace.closed:
                before = time.monotonic()
                if hasattr(self.arm, "read_pose_with_joints"):
                    self.pose, joints = self.arm.read_pose_with_joints()
                    if len(self.pose) != 6 or not all(math.isfinite(v) for v in self.pose):
                        raise RuntimeError("Некорректная поза фланца")
                else:
                    self.pose, joints = self._read_pose(), None
                sv = self.job.get("servo", {})
                self._record("pose", flange=self.pose, joints=joints, chunk=sv.get("ci"),
                             command=self.job["cur"], latency_s=time.monotonic()-before,
                             paused=self.job["paused"] or self.job["held"], pct=self._speed_pct)
            elif self._check_job and not (self.job or self.guiding or self.scanning or jogging):
                # Only the panel uses this pose. Check and run each read a fresh
                # starting pose via _working_pose. No throttling during motion.
                now = time.monotonic()
                if now >= self._check_job["next_live"]:
                    self._check_job["next_live"] = now + CHECK_LIVE_S
                    self.pose = self._read_pose()
            else:
                self.pose = self._read_pose()
        except Exception:
            self.pose = self.j6_live = None
            self._changed()
            if self.job or self.guiding or self.scanning:
                self.abort("Потеряно чтение позы фланца")
            raise
        if jogging or self.job or self.guiding or self.scanning or self._check_job:
            self.j6_live = None
            self._j6_next = 0.
        elif self.limits is not None and time.monotonic() >= self._j6_next:
            self._j6_next = time.monotonic() + 1.
            self.j6_live = None
            if hasattr(self.arm, "read_joint_pose"):
                self.j6_live = wrist.position(self.arm.read_joint_pose(), self.limits)
        if self.job is None and self._discard_stale_program_state():
            return
        if self.scanning:
            self._scan_tick()
        if not self.guiding:
            self._walk_done()
        if self.guiding:
            try:
                self.guide.tick(self)
            except RuntimeError as exc:
                self.stop(str(exc))
            return
        if self.job is not None:
            j, now = self.job, time.monotonic()
            if not (j.get("paused") or j.get("held")):   # время в движении -- без пауз (для остатка)
                j["t_move"] = j.get("t_move", 0.0) + now - j.get("t_tick", now)
                _remaining_tick(j, self._speed_pct)
            j["t_tick"] = now
            try:
                if (self._servo_tick if self.job.get("servo") else self._stream_tick)(self.job):
                    self._trace_end("completed")
                    self.msg(self._done_text(self.job))
                    self.job = None
            except RuntimeError as e:
                self.abort(f"{str(e).rstrip('.')}. Проверьте позицию и траекторию заново")
        elif self._check_job is not None:
            self._check_tick()
        elif self._ovr_pending is not None and self.arm.is_motion_done():
            self._set_override(self._ovr_pending)

    # --- состояние для страницы ------------------------------------------------------------------------

    def snapshot(self) -> dict:
        live = None
        if self.pose is not None:
            tip = self._tip(self.pose)
            live = dict(flange=[round(v, 2) for v in self.pose], base=[round(v, 2) for v in tip])
            dz = float(self._cutter_dir(self.pose[3:6])[2])
            live["down_deg"] = round(math.degrees(math.acos(max(-1.0, min(1.0, -dz)))), 2)   # фреза от вертикали
            if self.ucs is not None:
                u = U.to_ucs(self.ucs, tip)
                live["raw"] = [round(v, 3) for v in u]
                corr = self.twist if self.surface_method == "fast" else getattr(self.survey, "grid", None)
                live["outside"] = bool(self.survey and corr and not corr.inside(*u[:2]))
                if corr and not live["outside"]:
                    u = [u[0], u[1], u[2] - corr.dz(u[0], u[1])]
                live.update(ucs=[round(v, 2) for v in u], prog=[round(a - b, 2) for a, b in zip(u, self.zero)])
                if self.fixed_rpy is not None:
                    from rawshan.scan.scan_region import rotation_diff_deg
                    live["turn"] = round(rotation_diff_deg((0, 0, 0, *self.pose[3:6]), (0, 0, 0, *self.fixed_rpy)), 1)
        surface = self.survey.snapshot() if self.survey else dict(
            mode=self.surface_method, ready=self.surface_method == "fast", missing=None)
        surface.update(rev=self.surface_rev, scanning=bool(self.scanning), notice=self.surface_notice,
                       guide=self.guide.snapshot() if self.guide else None)
        j = self._check_job
        r = self.job
        run = None if r is None else dict(
            program=r["program"], lift=r["lift"], what=r.get("what", "program"), done=r["cur"], total=len(r["cmds"]),
            paused=r["paused"] or r["held"], prompt=r["prompt"],
            line=r["cmds"][min(r["cur"], len(r["cmds"]) - 1)]["line"] if r["cmds"] else 0,
            elapsed_s=round(time.monotonic() - r["t0"]),
            **(self._servo_remaining(r) if r.get("servo") else _remaining(r, self._speed_pct)))
        pa = self.part_axes
        axes = self.jog_axes().round(6).tolist() if self.ucs is not None or pa is not None else None
        return dict(connected=self.arm is not None, run=run, build=dict(self.build),
                    trace=self.trace.snapshot() if self.trace else dict(error=self.trace_error),
                    ucs_retract=True, tool_axis_verified=self.tool_axis_verified,
                    axes_rev=self.axes_rev, jog_rot=axes,
                    part_axes=None if pa is None else dict(kind=pa["kind"], level=bool(pa.get("level")),
                                                          turn=pa.get("turn"), rot=axes),
                    last_servo_error=self.last_servo_error, j6_live=self.j6_live,
                    ucs_targets=self._targets_snapshot(), resume_at=self.resume_at, speed_pct=self._speed_pct,
                    mode=self._store.get("mode", "queue"), limits=self.limits_run,
                    limits_range=self.limits_range, lin_vmax=self.lin_vmax,
                    tool_axis=list(self.tool_axis),
                    outward=None if self.ucs is None else U.rot(*self.ucs[3:6])[:, 2].round(4).tolist(),
                    tool_to_part_deg=None if self.tool_to_part_deg is None else round(self.tool_to_part_deg, 2),
                    ucs_mode=None if self.ucs is None else ("tool" if self.fixed_rpy else "3pt"),
                    points=list(self.points), touch_seq=self.touch_seq, ucs=self.ucs, ucs_source=self.ucs_source,
                    surface_normal=self.surface_normal,
                    ucs_name=self.ucs_name, zero=self.zero, fixed_rpy=self.fixed_rpy,
                    ucs_points=[U.to_ucs(self.ucs, p) if (self.ucs and p) else None for p in self.points],
                    twist=None if self.twist is None else dict(z4=round(self.twist.z4, 3),
                                                               deg=round(self.twist.angle_deg, 3)),
                    saved=[dict(name=k, created=v.get("created", "")) for k, v in sorted(self._store["ucs"].items())],
                    program=self.program, live=live, check=self.check, surface=surface,
                    checking=None if j is None else dict(program=j["program"], phase=j["progress"]["phase"],
                                                         done=j["done"], total=j["total"],
                                                         elapsed=round(time.monotonic()-j["t0"]),
                                                         pct=round(100 * j["done"] / j["total"]) if j["total"] else 0))
