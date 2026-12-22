"""ChArUco wizard. Only the service loop may talk to the arm. No queued motion."""
from concurrent.futures import Future
import math
from pathlib import Path
import secrets
import tempfile
import threading
import time

import numpy as np

from rawshan.calib import auto_board as B, auto_capture, calib_color, collect as C, to_base
from rawshan.core import paths
from rawshan.motion.arm_route import route_check
from rawshan.processes.milling import check, guided, ucs as U, scan_map
from rawshan.scan import scan_region as SR

COMMANDS = {"calib_plan": {"owner", "rev", "radius"},
            "calib_start": {"owner", "rev", "gap", "confirm"},
            "calib_save": {"owner", "rev", "confirm"},
            "calib_cancel": {"owner", "rev"}}
SPEED = 12.
RESERVE = 30.
SETTLE_WAIT = 3.   # после перехода рука ещё качается: ждём, пока две позы через 0,3 с совпадут, не дольше
RETAKES = 2        # рука сдвинулась за время снимка: ждём остановки и переснимаем не больше стольких раз


def validate(name, args):
    if (set(args) != COMMANDS[name] or any(type(args[k]) is not int or not 0 < args[k] < 2**53
                                         for k in ("owner", "rev"))
            or "confirm" in args and args["confirm"] is not True):
        raise ValueError("Обновите состояние калибровки и подтвердите выбранное действие")
    for k, low, high in (("radius", 150, 400), ("gap", 30, 400)):
        if k in args and (type(args[k]) not in (float, int) or not low <= args[k] <= high):
            raise ValueError(f"Нужно измерение от {low} до {high} мм")


def signature():
    files = ("hand_eye.json", "color_depth.json", "color_intrinsics.json", "depth_pattern.npz",
             "milling_camera_tip.json")
    return tuple((s.st_mtime_ns, s.st_size) if (s := _stat(n)) else None for n in files)


def _stat(name):
    path = Path(paths.calib_file(name))
    return path.stat() if path.is_file() else None


def joints(m):
    q = np.asarray(m.arm.read_joint_pose(), float)
    if q.shape != (6,) or not np.isfinite(q).all():
        raise RuntimeError("Нет корректных углов суставов")
    return q


def ready(m):
    if m.stop_requested():
        raise RuntimeError("Запрошен СТОП")
    s = m.arm.read_state()
    if (s.error or s.emergency_stop or s.light_curtain_tripped or s.paused or
            not s.enabled or not s.powered or not s.box_connected):
        raise RuntimeError("Контроллер не готов. Проверьте защиту и состояние приводов")
    return not s.moving and m.arm.is_motion_done()


def stationary(m, expected, ref=None):
    check.require_frame(m.arm)
    if not ready(m):
        raise RuntimeError("Рука ещё движется")
    p = m._read_pose()
    if expected is not None and (math.dist(p[:3], expected[:3]) > guided.POSE_TOL or
                                 U.axis_angle_deg(p, expected) > .1):
        raise RuntimeError("Поза изменилась. Повторите проверку доски")
    if ref is not None and np.max(abs(joints(m)-ref)) > .5:
        raise RuntimeError("Конфигурация суставов изменилась")
    return p


def bounds(m):
    if (m.space is None or m.limits is None or m.lin_vmax is None or not math.isfinite(m.lin_vmax)
            or m.lin_vmax <= 0 or np.shape(m.limits) != (2, 6) or np.shape(m.vmax) != (6,)
            or not np.isfinite(m.limits).all() or not np.isfinite(m.vmax).all()
            or not math.isfinite(m.limits_run["rapid"]) or m.limits_run["rapid"] <= 0
            or min(m.vmax) <= 0 or np.any(np.subtract(*m.limits) >= 0)):
        raise RuntimeError("Не прочитаны пределы движения контроллера")
    lo, hi = m.space.get("xyz_min"), m.space.get("xyz_max")
    if np.shape([lo, hi]) != (2, 3) or not np.isfinite([lo, hi]).all() or np.any(np.subtract(lo, hi) >= 0):
        raise RuntimeError("Неизвестны границы рабочего пространства")


def clearance(home, p, radius):
    # For ANY rigid point of norm <= radius in flange axes, maximum loss in base Z.
    lever = np.linalg.norm(U.rot(*home[3:])[2] - U.rot(*p[3:])[2])
    return float(home[2] - p[2] + radius * lever)


def pose(t):
    return tuple(map(float, (*t[:3, 3], *U.rpy(t[:3, :3]))))


class Wizard:
    def __init__(self):
        self.phase, self.label = "idle", "Наведите камеру на центр доски"
        self.rev = secrets.randbits(48) + 1
        self.owner = self.thread = self.folder = self.report = self.plan = None
        self.image = None
        self.result = self.observed = None
        self.samples, self.rows, self.progress = [], [], 0
        self.number, self.retakes = None, 0
        self.cancel = threading.Event()

    @property
    def active(self):
        return self.owner is not None

    @property
    def busy(self):
        return self.active or bool(self.thread and self.thread.is_alive())

    def snapshot(self):
        return dict(phase=self.phase, label=self.label, busy=self.busy, rev=self.rev,
                    progress=self.progress, count=len(self.samples), total=B.COUNT, rows=self.rows,
                    controls=B.CONTROL, plan=self.plan, observation=self.observed, report=self.report,
                    folder=self.folder.name if self.folder else None,
                    image=self.image[0] if self.image else None)

    def heartbeat(self, owner):
        now = time.monotonic()
        if self.active and self.owner == owner and now-self.seen < guided.HEARTBEAT:
            self.seen, self.paired = now, True

    def _link(self, m):
        if (self.cancel.is_set() or m.stop_requested() or time.monotonic()-self.seen >= guided.HEARTBEAT):
            raise RuntimeError("Нет связи с вкладкой калибровки или получен СТОП")
        if time.monotonic() > self.deadline:
            raise RuntimeError("Истекло время этапа. Повторите проверку доски")

    def _stage(self, phase, label, timeout=30):
        self.phase, self.label = phase, label
        self.deadline = time.monotonic() + timeout

    def abort(self, why):
        if self.active:
            self.cancel.set()
            self.owner = self.result = None
            self.rev += 1
            self._stage("failed", why)

    def _work(self, fn, *args):
        self.pending = f = Future()

        def worker():
            try:
                f.set_result(fn(*args))
            except BaseException as e:
                f.set_exception(RuntimeError(str(e) or "Сбой обработки Ferret"))

        self.thread = threading.Thread(target=worker, name="mill-calibration", daemon=True)
        self.thread.start()

    def command(self, m, name, args):
        validate(name, args)
        if args["rev"] != self.rev or self.active and args["owner"] != self.owner:
            raise RuntimeError("Калибровка изменилась или запущена в другой вкладке")
        if name == "calib_cancel":
            if self.phase not in ("review", "preview"):
                raise RuntimeError("Для прерывания обхода нажмите СТОП")
            self.abort("Отменено. Файлы калибровки не изменены")
            return
        if name == "calib_plan":
            if self.busy or m.job or m.guide or m.scanning or m._check_job or (
                    m._capture_thread and m._capture_thread.is_alive()):
                raise RuntimeError("Завершите текущую операцию и отмените другие маршруты")
            m._need_arm()
            bounds(m)
            home = stationary(m, None)
            initial = joints(m)
            if hasattr(m.arm, "cps"):
                if C.check_rpy_convention(m.arm.cps) > C.RPY_TOL_DEG:
                    raise RuntimeError("Порядок углов не совпал с контроллером")
                flange, _ = C.read_flange(m.arm.cps)
                if not C.same_pose(home, flange):
                    raise RuntimeError("Проверьте остановку, нулевой TCP и оси базы контроллера")
            stamp = signature()
            pair, _ = to_base.camera_pair()
            if pair is None or not Path(calib_color.OUT_FILE).is_file():
                raise RuntimeError("Нужна исходная привязка камеры. Сначала выполните ручной сбор ChArUco")
            tip = scan_map.tip_flange()
            he = B.matrix(pair[0])
            if (np.linalg.norm(he[:3, 3]) > args["radius"] or
                    tip is not None and np.linalg.norm(tip) > args["radius"]):
                raise RuntimeError("Указанный радиус меньше вылета оснастки")
            Path(paths.HANDEYE_RUNS_DIR).mkdir(parents=True, exist_ok=True)
            folder = Path(tempfile.mkdtemp(prefix=time.strftime("%Y%m%d_%H%M%S_auto_"),
                                           dir=paths.HANDEYE_RUNS_DIR))
            self.__init__()
            self.folder, self.stamp, self.he = folder, stamp, he
            self.home = self.expected = tuple(home)
            self.color_depth = B.matrix(pair[1])
            self.ref = initial
            self.radius = args["radius"]
            self.speed = min(SPEED, m.lin_vmax, m.limits_run["rapid"])
            self._stage("arming", "Ожидаю связь с вкладкой для проверки без движения")
            self.seen, self.paired, self.owner = time.monotonic(), False, args["owner"]
            return
        if not self.active or (name, self.phase) not in (("calib_start", "preview"), ("calib_save", "review")):
            raise RuntimeError("Нет актуального маршрута или проверенного результата")
        self._link(m)
        self._unchanged()
        stationary(m, self.expected, self.ref)
        if name == "calib_start":
            if args["gap"] < self.plan["required"]:
                raise RuntimeError("Недостаточный зазор до стола. Обход не начат")
            self.gap, self.paired = args["gap"], False
            self.rev += 1
            self._stage("armed", "Жду подтверждения связи. Первый снимок на месте")
            m._changed()
            return
        if self.result is None or not self.report["passed"]:
            raise RuntimeError("Проверка точности не пройдена")
        self._link(m)
        C.save_pair(self.folder, *self.result)
        self.rev += 1
        self.owner = self.result = None
        m._invalidate_ucs()
        m.points, m.point_poses = [None]*4, [None]*4
        m.part_axes = None
        self._stage("saved", "Привязки сохранены. Заново измерьте кончик фрезы и снимите UCS")

    def _unchanged(self):
        if signature() != self.stamp:
            raise RuntimeError("Файлы привязки изменились. Повторите проверку")

    def _photo(self, m, n):
        self.before = stationary(m, self.expected, self.ref)
        if n != self.number:
            self.retakes = 0
        self.number = n
        self._stage("photo", f"Снимок {n} из {B.COUNT}" if n else "Проверяю доску без движения", 32)
        self._work(auto_capture.capture, self.folder, n, self.cancel)

    def _read(self, m):
        n = self.number
        after = stationary(m, self.expected, self.ref)
        if not C.same_pose(self.before, after):
            moved = (f"на {math.dist(self.before[:3], after[:3]):.3f} мм и {U.axis_angle_deg(self.before, after):.3f}° "
                     f"при допуске {C.STILL_MM:g} мм и {C.STILL_DEG:g}°")
            if self.retakes >= RETAKES:
                raise RuntimeError(f"Рука сместилась во время снимка {n} {moved}. Пересъёмок: {RETAKES}")
            # После джойстика или перехода рука ещё ползёт (2026-12-22: обрыв на снимке 1 в стартовой
            # позе). Кадр не берём: ждём две совпавшие позы подряд и снимаем этот ракурс заново.
            self.retakes += 1
            self.next_photo = n
            self._stage("settle", f"Рука сместилась во время снимка {n} {moved}. Жду остановки и переснимаю")
            self.settled = time.monotonic(), after
            self.settle_from = self.settled[0]
            return
        file = self.folder/f"pose_{n:02d}.jpg"
        if file.is_file():
            self.image = secrets.randbits(48)+1, file.read_bytes()
        data = self.pending.result()
        c = B.check_view(data, first=n <= 1)
        self.observed = dict(corners=data["corners"], error=data["err_px"], depth=data["share"],
                             distance=round(float(B.center(c)[2]), 1))
        if n <= 1:
            self.observed.update(B.preflight(self.folder, n, c, self.color_depth, data["intr"]))
        base = C.pose_to_T(after)
        obs = base @ self.he @ c
        if not n:
            self.intr = data["intr"]
            self.world = obs
            frames = B.targets(C.pose_to_T(self.home), self.he, data)
            self.route = [self.home] + [pose(t) for t in frames[1:-1]] + [self.home]
            self.rows = [dict(n=i, delta=[round(x-y, 1) for x, y in zip(p[:3], self.home[:3])],
                              angle=round(U.axis_angle_deg(p, self.home), 1), control=i in B.CONTROL)
                         for i, p in enumerate(self.route, 1)]
            self.max_drop = 0.
            self._check(m, self.route[1:], True)
            return
        if data.pop("intr") != self.intr:
            raise RuntimeError("Изменился профиль глубины")
        B.compare(self.world, obs, start=n in (1, B.COUNT))
        self.samples.append(dict(data, flange=list(after), joints=joints(m).tolist()))
        if n < B.COUNT:
            self._check(m, [self.route[n]], False)
        else:
            self._stage("solving", "Считаю две привязки и проверяю четыре отложенных ракурса", 90)
            self._work(B.solve_folder, self.folder, dict(poses=self.samples, depth_intrinsics=self.intr,
                                                       controls=B.CONTROL, camera="color"))

    def _check(self, m, destinations, preview):
        start = stationary(m, self.expected, self.ref)
        seed = joints(m)
        pt = SR.ReachPoint(0, 0, 0)
        SR._judge(seed, m.limits, pt)
        SR._judge_space(start, m.space, pt)
        if pt.status != "ok":
            raise RuntimeError(f"Исходное положение отклонено. {pt.reason}")
        first = True

        def ik(p, q):
            nonlocal first
            drop = clearance(self.home, p, self.radius)
            if math.dist(p[:3], self.home[:3]) > 200 or U.axis_angle_deg(p, self.home) > 35:
                raise RuntimeError("Выход за границы обхода. Проверьте начальный ракурс")
            if preview:
                self.max_drop = max(self.max_drop, drop)
            elif drop + RESERVE > self.gap:
                raise RuntimeError("Недостаточный зазор на переходе")
            sol = m.arm.inverse_kin(p, q, m._tcp())
            if sol is None or len(sol) != 6 or not np.isfinite(sol).all():
                raise RuntimeError("Кинематика отклонила ракурс. Измените исходную позу")
            if first and np.max(abs(np.subtract(seed, sol))) > .5:
                raise RuntimeError("Кинематика выбрала другое положение суставов")
            first = False
            self.end_joints = np.asarray(sol, float)
            return sol

        route = [(p, self.speed, f"Ракурс {i}") for i, p in enumerate(destinations, 2 if preview else len(self.samples)+1)]
        self.check = route_check(route, ik, start, seed, m.limits, m.vmax, m.space, start_speed=self.speed)
        self._stage("checking" if preview else "leg", "Проверяю весь путь без движения" if preview else
                    f"Проверяю переход к ракурсу {len(self.samples)+1}", 120 if preview else 30)

    def _advance_check(self, m):
        began = time.monotonic()
        try:
            for _ in range(16):
                self._link(m)
                done, total = next(self.check)
                if self.phase == "checking":
                    self.progress = round(100*done/total)
                if time.monotonic()-began > .04:
                    break
            return
        except StopIteration as result:
            if result.value["worst"] != "ok":
                raise RuntimeError("Маршрут отклонён. " + result.value["issues"][0][1])
        if self.phase == "checking":
            # Samples every degree. Keep allowance for the unsampled interval and tracking tolerance.
            self.plan = dict(required=math.ceil(self.max_drop + RESERVE + self.radius*.018 + 3),
                             span=math.ceil(max(math.dist(self.home[:3], p[:3]) for p in self.route)),
                             speed=self.speed, radius=self.radius)
            self.rev += 1
            self._stage("preview", "Маршрут проверен. Сверьте зазор и свободную зону", 180)
            return
        self._unchanged()
        start = stationary(m, self.expected, self.ref)
        dest = self.route[len(self.samples)]
        self._link(m)
        m.arm.move_to_pose(dest, speed_mm_s=self.speed, acc_mm_s2=50., radius_mm=0.)
        self._link(m)
        self.sent = time.monotonic()
        self.expected, self.ref = dest, self.end_joints
        duration = math.dist(start[:3], dest[:3])/self.speed
        self._stage("moving", f"Переход к ракурсу {len(self.samples)+1}",
                    10 + 2*max(duration, 2)*100/max(m._speed_pct, 1))

    def tick(self, m):
        self._link(m)
        self._unchanged()
        stopped = ready(m)
        m.pose = p = m._read_pose()
        if self.phase == "moving":
            if not stopped or time.monotonic()-self.sent < guided.SETTLE:
                return
            stationary(m, self.expected, self.ref)
            self._stage("settle", "Проверяю остановку")
            self.settled = time.monotonic(), p
            self.settle_from = self.settled[0]
            self.next_photo = len(self.samples)+1
            return
        if not stopped or math.dist(p[:3], self.expected[:3]) > guided.POSE_TOL or U.axis_angle_deg(p, self.expected) > .1:
            raise RuntimeError("Внешнее движение во время калибровки")
        if self.phase in ("arming", "armed") and self.paired:
            self._photo(m, 0 if self.phase == "arming" else 1)
        elif self.phase == "settle" and time.monotonic()-self.settled[0] >= .3:
            if not C.same_pose(self.settled[1], p):
                # Стоп контроллера наступает раньше, чем рука перестаёт качаться (2026-12-22: обрыв
                # на 3-м и 4-м ракурсе). Снимок -- только после двух совпавших поз подряд.
                now = time.monotonic()
                if now - self.settle_from < SETTLE_WAIT:
                    self.settled = now, p
                    return
                raise RuntimeError(f"Остановка не подтверждена за {SETTLE_WAIT:g} с. За 0,3 с фланец сместился "
                                   f"на {math.dist(self.settled[1][:3], p[:3]):.3f} мм и "
                                   f"{U.axis_angle_deg(self.settled[1], p):.3f}° при допуске "
                                   f"{C.STILL_MM:g} мм и {C.STILL_DEG:g}°")
            self._photo(m, self.next_photo)
        elif self.phase == "photo" and self.pending.done():
            self._read(m)
        elif self.phase in ("checking", "leg"):
            self._advance_check(m)
        elif self.phase == "solving" and self.pending.done():
            self.report, self.result = self.pending.result()
            if not self.report["passed"]:
                raise RuntimeError("Контроль точности не пройден. Действующие файлы сохранены без изменений")
            self.rev += 1
            self._stage("review", "Проверка пройдена. Подтвердите запись обеих привязок", 300)
