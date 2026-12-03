"""Фрезерный «станок» без станции: UCS детали, ноль программы, инструмент, программа, «Проверить» и запуск
очередью MoveL / MoveC (stream.py). Нужны только рука (ElfinArm или tests/fakes.FakeArm) и функция сообщений
-- ни камеры, ни скана, ни станции. Им пользуется отдельное приложение фрезеровщика (apps/mill).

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
import json
import math
import os
import re
import time

import numpy as np

from rawshan.processes.milling import check as C
from rawshan.processes.milling import gcode as G
from rawshan.processes.milling import programs as P
from rawshan.processes.milling import stream as S
from rawshan.processes.milling import ucs as U

CHECK_CALLS_PER_TICK = 20
MAX_MARKS = 3000                     # отмеченные точки проверки для 3D-просмотра
LONG_MOVE_MM = 150.0                 # дальше -- нужно второе нажатие
CONFIRM_WINDOW_S = 10.0
TILT_STEP_DEG = 1.0                  # поворот фрезы -- шагами по градусу, кончик на месте
TILT_MM_S = 10.0                     # скорость фланца при повороте
ALIGN_MAX_DEG = 30.0                 # «Выровнять вниз» -- только если фреза уже почти вертикальна
STREAM_AHEAD = 30                    # команд в очереди контроллера наперёд
_UCS_NAME = re.compile(r"^[\w\- .Ѐ-ӿ]{1,40}$")

# команды страницы и их аргументы (сервер пропускает только эти)
COMMANDS = {
    "tool": {"length"},             # длина инструмента по оси фланца, мм (0 = сам фланец)
    "ucs_point": {"n"},             # 1, 2, 3: кончик инструмента здесь -- точка n
    "ucs_compute": set(),
    "ucs_save": {"ucs"},
    "ucs_load": {"ucs"},
    "ucs_delete": {"ucs"},
    "zero_here": set(),             # ноль программы = кончик здесь (в UCS)
    "zero_reset": set(),            # ноль программы = начало UCS (точка 1)
    "program": {"program"},
    "check": set(),
    "check_cancel": set(),
    "run": {"lift", "force"},       # lift > 0: прогон в воздухе, вся программа выше на столько мм;
                                    # force=1 -- прогон в воздухе несмотря на красные точки проверки
    "pause": set(),
    "resume": set(),                # после паузы / просьбы включить шпиндель
    "stop": set(),
    "speed": {"pct"},               # override контроллера, 1..100 %
    "limits": {"feed", "rapid", "acc"},  # макс. подача и холостой ход (мм/с), ускорение (мм/с²) -- для запуска
    "tilt": {"a", "b"},             # наклон фрезы к детали: A вокруг X детали, B вокруг Y, градусы (0, 0 = перпендикулярно)
    "tilt_here": set(),             # наклон = как фреза стоит сейчас
    "tilt_go": set(),               # повернуть фрезу на заданный наклон вокруг кончика
    "tool_axis": {"ax", "ay"},      # ось фрезы к фланцу: поворот вокруг X, потом Y фланца, градусы (0, 0 = соосно)
    "tool_axis_down": set(),        # фреза сейчас смотрит строго вниз -- посчитать ось фрезы к фланцу
    "align_down": set(),            # довернуть фрезу строго вертикально вниз
    "ucs_tool": set(),              # UCS «по фрезе»: начало -- точка 1, Z против оси фрезы, X -- к точке 2, +Y -- в сторону точки 3;
                                    # ориентация фрезы всю программу -- как в точке 1
}
LIMITS = dict(feed=(1.0, 100.0), rapid=(1.0, 150.0), acc=(50.0, 3000.0))   # допустимые диапазоны


class Machine:
    def __init__(self, arm, msg, store_file):
        self.arm = arm                    # None -- не подключено
        self.msg = msg
        self.store_file = store_file
        self.pose = None                  # последняя поза фланца (база), обновляет tick()
        self.points = [None, None, None]  # кончик инструмента, база, мм
        self.point_poses = [None, None, None]   # поза фланца в момент снятия точки
        self.fixed_rpy = None             # UCS «по фрезе»: углы фланца на всю программу (как в точке 1)
        self.ucs = None                   # [x, y, z, rx, ry, rz]
        self.ucs_name = ""
        self.zero = [0.0, 0.0, 0.0]       # ноль программы в UCS
        self.program = ""
        self.check = None                 # отчёт последней проверки
        self._check_job = None            # идущая проверка
        self.job = None                   # идущая программа (очередь команд)
        self.limits = self.vmax = self.space = None   # пределы руки для проверки (on_connect)
        self._confirm = None
        self._speed_pct = 30
        self._ovr_pending = None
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

    def on_disconnect(self):
        self.job = None
        self._check_job = None
        self.arm = None
        self.pose = None

    # --- хранение: инструмент + именованные UCS ------------------------------------------------------

    def _load_store(self):
        try:
            with open(self.store_file, encoding="utf-8") as f:
                d = json.load(f)
        except (OSError, ValueError):
            d = {}
        d.setdefault("tool_len_mm", 0.0)
        d.setdefault("tcp_mm", [0.0, 0.0, float(d["tool_len_mm"])])   # кончик на оси фланца; tcp_try.py уточняет
        d.setdefault("ucs", {})
        d.setdefault("limits", dict(feed=S.RUN_MAX_MM_S, rapid=C.RUN_RAPID_MM_S, acc=S.ACC_MM_S2))
        d.setdefault("tilt", [0.0, 0.0])
        d.setdefault("tool_axis", [0.0, 0.0])
        return d

    def _save_store(self):
        os.makedirs(os.path.dirname(self.store_file) or ".", exist_ok=True)
        with open(self.store_file, "w", encoding="utf-8") as f:
            json.dump(self._store, f, ensure_ascii=False, indent=1)

    @property
    def tool_len(self):
        return float(self._store["tcp_mm"][2])

    @property
    def tcp_offset(self):
        """Кончик инструмента во фланце, мм: [0, 0, длина] введённая или [x, y, z] из tcp_try.py."""
        return [float(v) for v in self._store["tcp_mm"]]

    def _tcp(self):
        return (*self.tcp_offset, 0.0, 0.0, 0.0)

    def _tip(self, pose):
        """Кончик инструмента (база, мм) для позы фланца."""
        return (np.asarray(pose[:3], float) + U.rot(*pose[3:6]) @ np.asarray(self.tcp_offset)).tolist()

    def _read_pose(self):
        return self.arm.read_tcp_pose().as_tuple()

    def _need_arm(self):
        if self.arm is None:
            raise RuntimeError("сначала подключитесь к роботу")
        if self.job is not None:
            raise RuntimeError("рука в движении -- сначала остановите её")

    def _changed(self):
        """Сменились UCS / ноль / инструмент / программа: прошлая проверка больше не годится."""
        self.check_cancel(quiet=True)
        self.check = None

    # --- команды -------------------------------------------------------------------------------------

    def command(self, name, **kw):
        """Команда страницы по имени (COMMANDS). Неверная -- RuntimeError."""
        if name not in COMMANDS:
            raise RuntimeError(f"неизвестная команда {name}")
        kw = {k: v for k, v in kw.items() if k in COMMANDS[name]}
        return getattr(self, {"tool": "set_tool", "program": "open_program", "speed": "set_speed",
                              "check": "start_check", "limits": "set_limits",
                              "tilt": "set_tilt", "tool_axis": "set_tool_axis"}.get(name, name))(**kw)

    @property
    def limits_run(self):
        return dict(self._store["limits"])

    def set_limits(self, feed=None, rapid=None, acc=None):
        """Макс. подача, скорость холостых ходов (мм/с), ускорение (мм/с²) -- для следующего запуска. Во время
        программы скорость меняет только ползунок % (override контроллера)."""
        lim = self._store["limits"]
        for k, v in (("feed", feed), ("rapid", rapid), ("acc", acc)):
            if v is None:
                continue
            lo, hi = LIMITS[k]
            v = float(v)
            if not lo <= v <= hi:
                raise RuntimeError(f"{ {'feed': 'подача', 'rapid': 'холостой ход', 'acc': 'ускорение'}[k]}: {lo:g}…{hi:g}")
            lim[k] = round(v, 1)
        self._save_store()
        self.msg(f"Запуск: подача до {lim['feed']:g} мм/с, холостой ход {lim['rapid']:g} мм/с, "
                 f"ускорение {lim['acc']:g} мм/с²" + (" (для следующего запуска)" if self.job else ""))

    @property
    def tilt(self):
        return tuple(float(v) for v in self._store["tilt"])

    def _tool_rpy(self, pose):
        if self.fixed_rpy is not None:                # UCS «по фрезе»: как поставили в нуле
            return tuple(self.fixed_rpy)
        return C.tool_rpy(self.ucs, pose[3:6], self.tilt)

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
        self._save_store()
        self._changed()
        self.msg("Ось фрезы " + ("соосна фланцу" if ax == ay == 0 else f"к фланцу: {ax:g}° вокруг X, {ay:g}° вокруг Y") +
                 (" -- UCS «по фрезе» снимите заново" if self.fixed_rpy is not None else ""))

    def tool_axis_down(self):
        """Фреза сейчас смотрит строго вниз (по уровню): направление вниз в осях фланца -> углы ax, ay оси фрезы."""
        if self.arm is None:
            raise RuntimeError("сначала подключитесь к роботу")
        d = U.rot(*self._read_pose()[3:6]).T @ np.array([0.0, 0.0, -1.0])
        ay = math.degrees(math.asin(max(-1.0, min(1.0, float(d[0])))))
        ax = math.degrees(math.atan2(-float(d[1]), float(d[2])))
        self._store["tool_axis"] = [round(ax, 2), round(ay, 2)]
        self._save_store()
        self._changed()
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(d[2])))))
        self.msg(f"Ось фрезы взята: к оси фланца {tilt:.1f}° (X {ax:.1f}°, Y {ay:.1f}°). "
                 + ("UCS «по фрезе» -- «Посчитать заново» (точки снимать не нужно, если фрезу между ними не поворачивали)"
                    if self.fixed_rpy is not None or any(self.points) else "Теперь снимайте точки UCS"))

    def ucs_tool(self):
        """UCS «по фрезе»: начало -- кончик в точке 1, Z -- против оси фрезы (фреза смотрит в −Z), X -- к точке 2
        (в плоскости, поперёк Z), Y -- поперёк X в сторону точки 3 (точка 3 должна быть с той стороны, куда Y
        выходит по правилу правой руки; иначе система была бы зеркальной -- ошибка с подсказкой). Программа пойдёт с той ориентацией фрезы, что в точке 1: длина фрезы и угол
        кронштейна на путь кончика не влияют (кончик смещён от фланца на один и тот же вектор)."""
        p1, p2, p3 = self.points
        q1, q2 = self.point_poses[0], self.point_poses[1]
        if p1 is None or p2 is None or p3 is None or q1 is None:
            raise RuntimeError("нужны точка 1 (ноль), точка 2 (вдоль +X) и точка 3 (вдоль +Y)")
        z = -self._cutter_dir(q1[3:6])
        v = np.subtract(p2, p1)
        x = v - z * float(v @ z)
        if np.linalg.norm(x) < 20.0:
            raise RuntimeError("точка 2 ближе 2 см к нулю (поперёк оси фрезы) -- отведите её дальше вдоль края")
        x = x / np.linalg.norm(x)
        y = np.cross(z, x)
        w = np.subtract(p3, p1)
        wy = float(w @ y)
        wp = w - z * float(w @ z)
        if np.linalg.norm(wp) < 20.0:
            raise RuntimeError("точка 3 ближе 2 см к нулю (поперёк оси фрезы) -- отведите её дальше вдоль края")
        if wy <= 0:
            raise RuntimeError("точка 3 не с той стороны: при таком X и фрезе ось +Y смотрит в другую сторону (иначе "
                               "деталь вырежется зеркально). Поменяйте края местами: точку 2 снимите вдоль края, где "
                               "была точка 3, а точку 3 -- вдоль края, где была точка 2. Или возьмите ноль в другом углу")
        edge = math.degrees(math.atan2(abs(float(wp @ x)), wy))      # отклонение края 0→3 от оси Y
        u = [*[float(a) for a in p1], *U.rpy(np.column_stack([x, y, z]))]
        self.ucs, self.ucs_name, self.zero = [round(a, 4) for a in u], "", [0.0, 0.0, 0.0]
        self.fixed_rpy = [round(float(a), 4) for a in q1[3:6]]
        self._changed()
        off = float(v @ z)
        self.msg(f"UCS по фрезе: начало в точке 1, X к точке 2 ({np.linalg.norm(v - z * off):.1f} мм), +Y к точке 3 "
                 f"({wy:.1f} мм), Z против оси фрезы. Фреза всю программу -- под тем же углом, что в точке 1")
        if edge > 3.0:
            self.msg(f"Край 0→3 отходит от оси Y на {edge:.1f}°: края детали не под прямым углом (или точки сняты "
                     "неточно). X -- точно по краю 0→2, Y -- перпендикулярно ему", "warn")
        if abs(off) > 2.0:
            self.msg(f"Точка 2 на {abs(off):.1f} мм {'выше' if off > 0 else 'ниже'} нуля по оси фрезы: край не поперёк "
                     "фрезы -- плоскость детали наклонена к ней или фреза стоит не перпендикулярно", "warn")
        if q2 is not None:
            from rawshan.scan.scan_region import rotation_diff_deg
            turn = rotation_diff_deg(q1, q2)
            if turn > 1.0:
                self.msg(f"Между точками 1 и 2 фреза повернулась на {turn:.1f}° -- для X это не важно, но двигайте "
                         "джойстиком, не поворачивая", "warn")

    def _no_tilt_in_tool_mode(self):
        if self.fixed_rpy is not None:
            raise RuntimeError("UCS «по фрезе»: угол фрезы -- как поставили в нуле. Нужен другой -- поставьте фрезу "
                               "под ним и снимите ноль заново")

    def set_tilt(self, a=0.0, b=0.0, quiet=False):
        self._no_tilt_in_tool_mode()
        a, b = float(a), float(b)
        m = C.TILT_MAX_DEG
        if not (-m <= a <= m and -m <= b <= m):
            raise RuntimeError(f"наклон фрезы: A и B от −{m:g} до {m:g}°")
        self._store["tilt"] = [round(a, 2), round(b, 2)]
        self._save_store()
        self._changed()
        if not quiet:
            self.msg(f"Наклон фрезы: A {a:.1f}°, B {b:.1f}°" + (" (перпендикулярно детали)" if a == b == 0 else "") +
                     " -- «Поставить под угол» повернёт её; программа пойдёт с этим углом")

    def tilt_here(self):
        self._no_tilt_in_tool_mode()
        if self.ucs is None:
            raise RuntimeError("наклон считается от детали -- сначала задайте UCS")
        self._need_arm()
        a, b = C.tilt_of(self.ucs, self._read_pose()[3:6])
        m = C.TILT_MAX_DEG
        if abs(a) > m + 0.05 or abs(b) > m + 0.05:
            raise RuntimeError(f"фреза сейчас наклонена на A {a:.1f}°, B {b:.1f}° -- больше {m:g}°")
        self.set_tilt(max(-m, min(m, a)), max(-m, min(m, b)), quiet=True)
        self.msg(f"Наклон фрезы взят с руки: A {a:.1f}°, B {b:.1f}°")

    def tilt_go(self):
        """Повернуть фрезу на заданный наклон вокруг кончика: очередь MoveL по градусу, кончик стоит на месте."""
        if self.ucs is None:
            raise RuntimeError("наклон считается от детали -- сначала задайте UCS")
        self._need_arm()
        if self._check_job is not None:
            raise RuntimeError("идёт проверка")
        pose = self._read_pose()
        a, b = self.tilt
        what = "углу нуля" if self.fixed_rpy is not None else f"A {a:.1f}°, B {b:.1f}°"
        self._rotate_job(pose, self._tool_rpy(pose), f"к {what}", f"Фреза уже под углом: {what}", "tilt")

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
                         done="Фреза выровнена вертикально вниз" +
                         ("" if self.tool_len > 0 else " -- кончик мог сместиться: касание делайте после выравнивания"))

    def _rotate_job(self, pose, target, what, already, kind, done=None):
        """Поворот фрезы на месте к углам фланца target: очередь MoveL по градусу, кончик стоит на месте
        (при длине 0 -- фланец)."""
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
        self._set_override(self._speed_pct)
        seed = list(arm.read_joint_pose()) if hasattr(arm, "read_joint_pose") else [0.0] * 6
        self.job = dict(acc=200.0, cmds=cmds, pauses={}, asked=set(), sent=0, cur=0, start_pose=tuple(pose), seed=seed,
                        t0=time.monotonic(), t_last=0.0, rej_since=None, paused=False, held=False, pause_k=None,
                        prompt="", program="поворот фрезы", lift=0.0, what=kind, done=done)
        self.msg(f"Поворачиваю фрезу вокруг кончика {what} ({len(steps)} шагов)" +
                 ("" if self.tool_len > 0 else " -- длина инструмента 0: поворот вокруг фланца"))

    def set_tool(self, length=0.0):
        length = float(length)
        if not 0.0 <= length <= 400.0:
            raise RuntimeError("длина инструмента: 0…400 мм")
        self._store["tool_len_mm"] = round(length, 2)
        self._store["tcp_mm"] = [0.0, 0.0, round(length, 2)]       # введена: на оси фланца
        for k in ("tcp_at", "tcp_rms_mm"):
            self._store.pop(k, None)
        self._save_store()
        self._changed()
        self.msg(f"Длина инструмента {length:.1f} мм" + (" -- точки UCS снимите заново" if any(self.points) else ""))

    def ucs_point(self, n=1):
        n = int(n)
        if n not in (1, 2, 3):
            raise RuntimeError("точка 1, 2 или 3")
        self._need_arm()
        pose = self._read_pose()
        tip = self._tip(pose)
        self.points[n - 1] = [round(v, 3) for v in tip]
        self.point_poses[n - 1] = [round(v, 4) for v in pose]
        self.msg(f"UCS: точка {n} = ({tip[0]:.1f}, {tip[1]:.1f}, {tip[2]:.1f}) мм")

    def ucs_compute(self):
        if any(p is None for p in self.points):
            raise RuntimeError("нужны все три точки")
        try:
            u = U.from_3_points(*self.points)
        except U.UcsError as e:
            raise RuntimeError(str(e))
        flipped = False
        if self.pose is not None:     # Z из детали к инструменту (Z фланца смотрит в деталь)
            u, flipped = U.face_tool(u, U.rot(*self.pose[3:6])[:, 2])
        self.ucs, self.ucs_name, self.zero = [round(v, 4) for v in u], "", [0.0, 0.0, 0.0]
        self.fixed_rpy = None
        self._changed()
        p2, p3 = U.to_ucs(u, self.points[1]), U.to_ucs(u, self.points[2])
        self.msg(f"UCS установлен: начало в точке 1, X вдоль 1→2 ({p2[0]:.1f} мм), точка 3 на Y {p3[1]:.1f} мм, "
                 "Z — из детали к инструменту. Ноль программы — в точке 1")
        if flipped:
            self.msg("Точка 3 была справа от края 1→2 (если смотреть со стороны инструмента): чтобы Z смотрел "
                     "из детали, ось Y развёрнута -- +Y программы идёт ОТ точки 3. Хотите наоборот -- снимите "
                     "точку 3 по другую сторону края", "warn")

    def ucs_save(self, ucs=""):
        name = str(ucs).strip()
        if not _UCS_NAME.match(name):
            raise RuntimeError("имя UCS: буквы, цифры, пробел, _ - (до 40)")
        if self.ucs is None:
            raise RuntimeError("UCS не задан")
        self._store["ucs"][name] = dict(pose=self.ucs, points=self.points, zero=self.zero, fixed_rpy=self.fixed_rpy,
                                        created=time.strftime("%Y-%m-%d %H:%M"))
        self._save_store()
        self.ucs_name = name
        self.msg(f"UCS «{name}» сохранён")

    def ucs_load(self, ucs=""):
        name = str(ucs)
        d = self._store["ucs"].get(name)
        if d is None:
            raise RuntimeError(f"нет UCS «{name}»")
        self.ucs, self.ucs_name = list(d["pose"]), str(name)
        self.points = [list(p) if p else None for p in d.get("points", [None] * 3)]
        self.zero = list(d.get("zero", [0.0, 0.0, 0.0]))
        self.fixed_rpy = list(d["fixed_rpy"]) if d.get("fixed_rpy") else None
        self.point_poses = [None, None, None]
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

    def zero_here(self):
        if self.ucs is None:
            raise RuntimeError("сначала UCS")
        self._need_arm()
        self.zero = [round(v, 3) for v in U.to_ucs(self.ucs, self._tip(self._read_pose()))]
        self._changed()
        self.msg("Ноль программы: X {:.1f}, Y {:.1f}, Z {:.1f} мм в UCS".format(*self.zero))

    def zero_reset(self):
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
            self.program = name
            self._changed()

    def _parse(self):
        try:
            prog = G.parse(P.load_text(self.program))
        except P.ProgramError as e:
            raise RuntimeError(str(e))
        if not prog.ok:
            raise RuntimeError(f"в программе ошибки ({len(prog.errors)}), первая -- строка {prog.errors[0][0]}: "
                               f"{prog.errors[0][1]}")
        if not prog.moves:
            raise RuntimeError("в программе нет перемещений")
        return prog

    # --- «Проверить»: вся траектория через кинематику контроллера, рука стоит ---------------------------

    def start_check(self):
        from rawshan.motion.arm_route import route_check
        if self.ucs is None:
            raise RuntimeError("сначала задайте UCS детали")
        if not self.program:
            raise RuntimeError("откройте программу")
        self._need_arm()
        prog = self._parse()
        arm = self.arm
        pose = self._read_pose()
        rpy = self._tool_rpy(pose)
        route, marks, step = C.program_route(prog, self.ucs, self.zero, rpy)
        tcp = self._tcp()
        start = (*self._tip(pose), *pose[3:6])
        job = route_check(route, lambda p, seed: arm.inverse_kin(p, seed, tcp), start, arm.read_joint_pose(),
                          self.limits, self.vmax, self.space, step_mm=step)
        self._check_job = dict(job=job, marks=marks, done=0, total=0, t0=time.monotonic(), program=self.program,
                               points=len(route))
        self.check = None
        self.msg(f"Проверяю «{self.program}»: {len(route)} точек, шаг {step:.0f} мм, через кинематику "
                 "контроллера (рука не двигается)")

    def check_cancel(self, quiet=False):
        if self._check_job is not None:
            self._check_job = None
            if not quiet:
                self.msg("Проверка остановлена")

    def _check_tick(self):
        j = self._check_job
        try:
            for _ in range(CHECK_CALLS_PER_TICK):
                j["done"], j["total"] = next(j["job"])
        except StopIteration as stop:
            self._check_job = None
            self._finish_check(j, stop.value)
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
        self.check = dict(program=j["program"], worst=rep["worst"], counts=counts, issues=rep["issues"][:12],
                          n_issues=len(rep["issues"]), marks=marks, calls=rep.get("calls", 0),
                          seconds=round(time.monotonic() - j["t0"], 1), unchecked=max(0, unchecked))
        text = {"ok": "все точки в порядке", "warn": f"жёлтых {counts['warn']} (близко к пределу)",
                "bad": f"красных {counts['bad']}, жёлтых {counts['warn']} -- запускать нельзя"}[rep["worst"]]
        self.msg(f"Проверка «{j['program']}»: {text}", "info" if rep["worst"] == "ok" else "warn")
        for st, t in rep["issues"][:5]:
            self.msg(("Красное: " if st == "bad" else "Жёлтое: ") + t, "warn")

    # --- запуск: очередь MoveL / MoveC (stream.py) ----------------------------------------------------

    def _long_move_ok(self, target, where) -> bool:
        """Первый ход дальше LONG_MOVE_MM -- только со второго нажатия в течение CONFIRM_WINDOW_S."""
        dist = float(np.linalg.norm(np.subtract(target[:3], self._read_pose()[:3])))
        c = self._confirm
        if dist > LONG_MOVE_MM and not (c and time.monotonic() < c):
            self._confirm = time.monotonic() + CONFIRM_WINDOW_S
            self.msg(f"Рука уедет на {dist / 10:.0f} см {where}. Проверьте, что путь свободен, и нажмите кнопку "
                     f"ещё раз в течение {CONFIRM_WINDOW_S:.0f} с", "warn")
            return False
        self._confirm = None
        return True

    def run(self, lift=0.0, force=0):
        lift = float(lift)
        if not 0.0 <= lift <= 100.0:
            raise RuntimeError("подъём для прогона в воздухе: 0…100 мм")
        if self.ucs is None:
            raise RuntimeError("сначала задайте UCS детали")
        if not self.program:
            raise RuntimeError("откройте программу")
        c = self.check
        if c is None or c.get("program") != self.program:
            raise RuntimeError("сначала «Проверить» (после любой смены UCS, нуля, инструмента или программы)")
        if c["worst"] == "bad":
            if not (force and lift > 0):
                raise RuntimeError("проверка нашла красные точки -- «Старт» нельзя (прогон в воздухе -- с подтверждением)")
            self.msg(f"Прогон в воздухе НЕСМОТРЯ на красные точки проверки ({c['counts']['bad']}): если контроллер "
                     "встанет -- проверка была права. Рука на «СТОП»", "warn")
        self._need_arm()
        if self._check_job is not None:
            raise RuntimeError("идёт проверка")
        prog = self._parse()
        arm = self.arm
        pose = self._read_pose()
        rpy = self._tool_rpy(pose)
        lim = self._store["limits"]
        cmds, pauses = S.build(prog, self.ucs, self.zero, rpy, self.tcp_offset, self._tip(pose), lift,
                               max_feed=lim["feed"], rapid=lim["rapid"])
        if not cmds:
            raise RuntimeError("в программе нет перемещений")
        if not self._long_move_ok(cmds[min(1, len(cmds) - 1)]["to"], "к началу программы"):
            return
        arm.stop()
        arm.wait_until_ready()
        self._set_override(self._speed_pct)
        seed = list(arm.read_joint_pose()) if hasattr(arm, "read_joint_pose") else [0.0] * 6
        self.job = dict(acc=lim["acc"], cmds=cmds, pauses=pauses, asked=set(), sent=0, cur=0, start_pose=tuple(pose), seed=seed,
                        t0=time.monotonic(), t_last=0.0, rej_since=None, paused=False, held=False, pause_k=None,
                        prompt="", program=self.program, lift=lift)
        n_arc = sum(1 for c in cmds if c["kind"] == "C")
        what = f"Прогон в воздухе (+{lift:.0f} мм)" if lift else "Фрезеровка"
        self.msg(f"{what}: «{self.program}», {len(cmds)} команд ({len(cmds) - n_arc} прямых, {n_arc} дуг), "
                 f"скорость {self._speed_pct}%. СТОП -- красная кнопка. Сначала подъём над деталью и подход "
                 "к первой точке")

    def pause(self):
        s = self.job
        if s is None:
            raise RuntimeError("программа не идёт")
        if s["held"] or s["paused"]:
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
            s["asked"].add(s["pause_k"])
        s.update(paused=False, pause_k=None, prompt="")

    def stop(self, reason=""):
        """СТОП: рука встаёт, очередь контроллера очищается (GrpStop), программа снимается."""
        if self.arm is not None:
            self.arm.stop()
        was = self.job is not None
        self.job = None
        self._confirm = None
        self.msg("СТОП" + (f": {reason}" if reason else ": рука остановлена") +
                 (" -- программа прервана" if was else ""), "warn" if was or reason else "info")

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
        if self._ovr_pending is not None and idle:
            self._set_override(self._ovr_pending)
        limit = next((k for k in sorted(s["pauses"]) if k >= s["sent"] and k not in s["asked"]), n)
        if s["sent"] == limit < n and idle and now - s["t_last"] > 0.5:
            s.update(paused=True, pause_k=limit, prompt=s["pauses"][limit])
            self.msg(s["pauses"][limit], "warn")
            return False
        while s["sent"] < limit and s["sent"] - s["cur"] < STREAM_AHEAD:
            k = s["sent"]
            c = cmds[k]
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
            s.update(rej_since=None, sent=k + 1, t_last=now)
        return s["sent"] >= n and idle and now - s["t_last"] > 0.5

    def _done_text(self, job):
        if job.get("done"):
            return job["done"]
        if job.get("what") == "tilt":
            a, b = self.tilt
            return "Фреза под углом нуля" if self.fixed_rpy is not None else f"Фреза под углом A {a:.1f}°, B {b:.1f}°"
        return ("Прогон в воздухе завершён" if job.get("lift") else "Программа выполнена") + \
            f": «{job.get('program')}» за {time.monotonic() - job['t0']:.0f} с. Выключите шпиндель"

    def set_speed(self, pct=30):
        pct = int(max(1, min(100, float(pct))))
        self._speed_pct = pct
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

    def tick(self):
        """Из цикла сервиса (~20 раз в секунду): поза, очередь запуска, шаги проверки. Ошибка очереди --
        рука останавливается, программа снимается, причина -- в сообщениях."""
        if self.arm is None:
            return
        self.pose = self._read_pose()
        if self.job is not None:
            try:
                if self._stream_tick(self.job):
                    self.msg(self._done_text(self.job))
                    self.job = None
            except RuntimeError as e:
                self.stop(str(e))
        elif self._check_job is not None:
            self._check_tick()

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
                live.update(ucs=[round(v, 2) for v in u], prog=[round(a - b, 2) for a, b in zip(u, self.zero)])
                if self.fixed_rpy is not None:
                    from rawshan.scan.scan_region import rotation_diff_deg
                    live["turn"] = round(rotation_diff_deg((0, 0, 0, *self.pose[3:6]), (0, 0, 0, *self.fixed_rpy)), 1)
                else:
                    live["tilt"] = [round(v, 1) for v in C.tilt_of(self.ucs, self.pose[3:6])]
        j = self._check_job
        r = self.job
        run = None if r is None else dict(
            program=r["program"], lift=r["lift"], what=r.get("what", "program"), done=r["cur"], total=len(r["cmds"]),
            paused=r["paused"] or r["held"], prompt=r["prompt"],
            line=r["cmds"][min(r["cur"], len(r["cmds"]) - 1)]["line"] if r["cmds"] else 0,
            elapsed_s=round(time.monotonic() - r["t0"]))
        return dict(connected=self.arm is not None, run=run, speed_pct=self._speed_pct, limits=self.limits_run,
                    tool_len_mm=self.tool_len, tilt=list(self.tilt), tilt_max=C.TILT_MAX_DEG,
                    tool_axis=list(self.tool_axis), ucs_mode=None if self.ucs is None else ("tool" if self.fixed_rpy else "3pt"), tcp_mm=self.tcp_offset, tcp_at=self._store.get("tcp_at"),
                    tcp_rms_mm=self._store.get("tcp_rms_mm"), points=self.points, ucs=self.ucs,
                    ucs_name=self.ucs_name, zero=self.zero,
                    ucs_points=[U.to_ucs(self.ucs, p) if (self.ucs and p) else None for p in self.points],
                    saved=[dict(name=k, created=v.get("created", "")) for k, v in sorted(self._store["ucs"].items())],
                    program=self.program, live=live, check=self.check,
                    checking=None if j is None else dict(program=j["program"], done=j["done"], total=j["total"],
                                                         pct=round(100 * j["done"] / j["total"]) if j["total"] else 0))
