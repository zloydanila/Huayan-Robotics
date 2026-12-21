"""Opt-in, finite measurement itinerary. No contact search or autonomous cutting."""
import math
import time

import numpy as np

from rawshan.motion.arm_route import route_check
from rawshan.processes.milling import check as C, ucs as U, wrist
from rawshan.processes.milling.surface import MAX_Z

TRANSFER = 20.0       # relative to the taught plane, never inferred from unverified camera Z
WAIT_Z = 12.0
STEPS = (.1, .5, 2.)
MAX_VIEWS = 24
HEARTBEAT = 2.
SETTLE = .5
POSE_TOL = .2
STEP_TOL = .15    # ручной шаг Z: рука после MoveL качается на 0,05-0,1 мм (2026-12-18: СТОП на 0,045 и 0,085
                  # при 0,04); шаг 0,1 мм всё равно виден, касание пишется по фактической позе
STEP_Z_TOL = .05  # ... но по Z детали шаг должен совпасть с точностью до этого
WAIT_TOL = .5     # ожидание касания: длинная E10-L со шпинделем после переезда и при касании качается на
                  # 0,2-0,3 мм (2026-12-18: СТОП на 0,213 и 0,237 мм). Точку касания проверяет подтверждение.
HOLD_SPEEDS = (2., 10., 30.)   # мм/с, «держать» в панели обхода
HOLD_WATCHDOG = .35            # нет повтора от страницы столько -- стоп
HOLD_ACC = 300.                # торможение: на 30 мм/с ~1,5 мм, на 2 мм/с -- сотые
WALK_ACC = 300.                # переезды обходов: своё ускорение, не из панели резки (там 50 -- для фрезы)
WALK_TRAVEL = 40.              # переход над деталью на высоте перехода, мм/с
WALK_Z = 20.                   # отход и опускание до высоты ожидания, мм/с


def _frames(survey, low, high, clearance):
    """Translate a measured first footprint by integer node pitches.

    Predict overlap for planning only. Actual observations must still pass
    Survey.add_view. Never improvise further motions if a forecast was wrong.
    """
    if not survey.views or survey.footprint is None:
        raise RuntimeError("Сначала снимите и привяжите первый кадр")
    source, origin = survey.footprint
    if not clearance <= origin[2] <= 400:
        raise RuntimeError(f"Первый снимок нужен на Z от {clearance:g} до 400 мм в UCS")
    seen = np.isfinite(survey.raw)
    rows, cols = seen.shape
    dx, dy = survey.x[1]-survey.x[0], survey.y[1]-survey.y[0]
    # Cross-correlation counts overlaps for every possible displacement.
    shape = 2*rows-1, 2*cols-1
    kernel = np.fft.rfft2(source[::-1, ::-1], s=shape, axes=(0, 1))

    def overlap_count(mask):
        product = np.fft.rfft2(mask, s=shape, axes=(0, 1)) * kernel
        return np.rint(np.fft.irfft2(product, s=shape, axes=(0, 1)))

    shifts = np.indices(shape)
    yy, xx = shifts[0]-rows+1, shifts[1]-cols+1
    x, y = origin[0]+xx*dx, origin[1]+yy*dy
    allowed = ((low[0] <= x) & (x <= high[0]) & (low[1] <= y) & (y <= high[1]))
    area = overlap_count(np.ones(seen.shape))
    prev = origin[:2]
    frames = []
    while not seen.all():
        overlap = overlap_count(seen)
        gain = area - overlap
        valid = allowed & (gain > 0) & (overlap >= 3)
        if len(frames) >= MAX_VIEWS or not valid.any():
            raise RuntimeError("Нет маршрута с перекрытием в границах UCS. Добавьте кадр вручную или смените сетку")
        best = valid & (gain == gain[valid].max())
        distance = np.hypot(x-prev[0], y-prev[1])
        idx = np.unravel_index(np.argmin(np.where(best, distance, np.inf)), x.shape)
        i, j = int(xx[idx]), int(yy[idx])
        prev = float(x[idx]), float(y[idx])
        frames.append(("frame", [*prev, origin[2]]))
        src = source[max(0, -j):min(rows, rows-j), max(0, -i):min(cols, cols-i)]
        seen[max(0, j):min(rows, rows+j), max(0, i):min(cols, cols+i)] |= src
    return frames


def itinerary(s, clearance):
    if not TRANSFER <= clearance <= 80:
        raise RuntimeError("Высота перехода должна быть от 20 до 80 мм")
    if s.error or s.grid or s.candidate or s.shot:
        raise RuntimeError("Проверьте этап измерений")
    corners = np.array([p for p in s.corners if p], float)
    if len(corners) < 3 or not np.isfinite(corners).all() or np.max(np.abs(corners[:, 2])) > MAX_Z:
        raise RuntimeError("Проверьте исходные касания UCS и перепад высот")
    low, high = corners.min(axis=0)[:2] - .05, corners.max(axis=0)[:2] + .05
    if s.x[0] < low[0] or s.x[-1] > high[0] or s.y[0] < low[1] or s.y[-1] > high[1]:
        raise RuntimeError("Программа выходит за границы касаний UCS. Проверьте ноль и размеры")
    if s.mode == "auto":
        frames = _frames(s, low, high, clearance) if s.missing else []
        targets = s.targets[len(s.controls):]
    else:
        frames = []
        targets = [(x, y) for x, y in s.targets if np.isnan(s.raw[s.y.index(y), s.x.index(x)])]
    return frames + [("contact", [x, y, WAIT_Z]) for x, y in targets]


def legs(start, destination, clearance):
    """Separate, unblended stops. Only a vertical retract after the final contact."""
    x, y, z = start
    top = max(z, clearance, destination[2] if destination else clearance)
    route = []
    if top-z > .001:
        route.append(("Отход по +Z детали", [x, y, top], WALK_Z))
    if destination:
        a, b, h = destination
        if math.hypot(a-x, b-y) > .001:
            route.append(("Переход над деталью", [a, b, top], WALK_TRAVEL))
        if top-h > .001:
            route.append(("Позиционирование по Z", [a, b, h], WALK_Z))
    return route


class Guide:
    recheck_setup_pose = False

    def __init__(self, m, clearance):
        self.clearance = float(clearance)
        self._init_route(itinerary(m.survey, self.clearance), m._working_pose(), m.ucs, m.survey.digest)
        if m.fixed_rpy is not None:
            self.rpy = tuple(m.fixed_rpy)

    def _init_route(self, stops, pose, frame, digest):
        self.stops, self.frame, self.digest = stops, frame, digest
        if not self.stops:
            raise RuntimeError("Нет точек для обхода")
        self.tol = POSE_TOL
        self.expected = tuple(pose)
        self.rpy = self.expected[3:6]
        self.start = U.to_ucs(self.frame, self.expected[:3])
        if not -MAX_Z <= self.start[2] <= 400:
            raise RuntimeError("Проверьте исходную высоту в UCS")
        self.index = 0
        self.owner = None
        self.phase = "preview"
        self.label = "Маршрут рассчитан. Движение не начато"
        self.route = []
        self.step = False
        self.reason = ""
        self.created = time.monotonic()

    @property
    def active(self):
        return self.owner is not None

    def snapshot(self):
        return dict(active=self.active, phase=self.phase, label=self.label, index=self.index,
                    start=self.start, stops=self.stops, clearance=self.clearance, wait_z=WAIT_Z,
                    stepping=self.step, holding=self.phase == "hold", hold_speeds=HOLD_SPEEDS)

    def alive(self):
        return time.monotonic() - self.last_seen < HEARTBEAT

    def link_error(self):
        age = time.monotonic() - self.last_seen
        return (f"Потеряна связь со страницей обхода. Нет сигнала от вкладки {age:.2f} с "
                f"(предел {HEARTBEAT:g} с). Этап «{self.label}»")

    def _require_link(self, m):
        if m.stop_requested():
            raise RuntimeError("Получена команда СТОП")
        if not self.alive():
            raise RuntimeError(self.link_error())

    def _stationary(self, m):
        pose = m._working_pose()
        C.require_orientation(pose, self.rpy)
        drift = math.dist(pose[:3], self.expected[:3])
        if drift > self.tol:
            raise RuntimeError(f"Исходная поза изменилась на {drift:.3f} мм (допуск {self.tol:g} мм, "
                               f"этап «{self.label}»). Рассчитайте маршрут заново")
        return pose

    def start_motion(self, m, owner):
        if self.active or type(owner) is not int or owner <= 0 or time.monotonic()-self.created > 120:
            raise RuntimeError("Рассчитайте маршрут заново")
        if any(v is None for v in (m.limits, m.space, m.vmax, m.lin_vmax)):
            raise RuntimeError("Не прочитаны ограничения робота. Переподключите руку")
        if m._parse()[1] != self.digest:
            raise RuntimeError("Программа изменилась. Пересоберите карту")
        pose = self._stationary(m)
        wrist.require_start(m.arm.read_joint_pose(), m.limits, guided=True)
        self._begin(m, pose)
        # Обход едет на 100% скорости контроллера: ползунок -- для резки. После обхода machine.tick вернёт его.
        if m._speed_pct != 100 and m._set_override(100, quiet=True):
            m._walk_ovr = True
        self.last_seen = time.monotonic()
        self.owner = owner
        self.phase, self.label = "armed", "Ожидаю связь с панелью"
        self.paired = False

    def _begin(self, m, pose):
        pass

    def heartbeat(self, owner):
        if self.active and self.owner == owner and self.alive():
            self.last_seen = time.monotonic()
            self.paired = True

    def _advance(self, m):
        s = m.survey
        while self.index < len(self.stops) and self.stops[self.index][0] == "frame" and not s.missing:
            self.index += 1
        destination = None
        if self.index < len(self.stops) and not s.error:
            kind, destination = self.stops[self.index]
            if kind == "contact" and (s.target() is None or math.dist(s.target(), destination[:2]) > .001):
                raise RuntimeError("Карта неполная. Доснимите серые узлы и пересчитайте маршрут")
        else:
            kind = "finish"
            self.reason = s.error
        self._travel(m, destination, kind)

    def _travel(self, m, destination, kind):
        pose = self._stationary(m)
        self._prepare(m, pose, legs(U.to_ucs(self.frame, pose[:3]), destination, self.clearance), kind)

    def _prepare(self, m, pose, legs_to_check, kind, manual_step=False):
        self.expected = tuple(pose)
        self.route = [((*U.from_ucs(self.frame, xyz), *pose[3:6]),
                       min(speed, m.lin_vmax, m.limits_run["rapid"]), name)
                      for name, xyz, speed in legs_to_check]
        if any(not np.isfinite(p).all() or not 0 < speed <= WALK_TRAVEL for p, speed, _ in self.route):
            raise RuntimeError("Некорректный маршрут")
        self.kind = kind
        self.step = manual_step
        self.phase, self.label = "check", "Проверка перехода"

        def ik(p, seed):
            solution = m.arm.inverse_kin(p, seed, m._tcp())
            if solution is None or len(solution) != 6 or not np.isfinite(solution).all():
                raise RuntimeError("Обход недоступен. Нет решения кинематики")
            return solution

        joints = m.arm.read_joint_pose()
        if len(joints) != 6 or not np.isfinite(joints).all():
            raise RuntimeError("Не удалось прочитать положение суставов")
        wrist.require_start(joints, m.limits, guided=True)
        self.check = route_check(self.route, ik,
                                 pose, joints, m.limits, m.vmax, m.space,
                                 start_speed=self.route[0][1] if self.route else 1., step_mm=5.)
        self.deadline = time.monotonic()+30

    def _contact(self, m):
        return m.survey.target(), m.survey.tolerance

    def _record(self, m, pose, p):
        m.survey.touch(p)

    def manual(self, m, owner, step=None):
        if not self.active or self.phase != "wait" or owner != self.owner or not self.alive():
            raise RuntimeError("Нет активного ожидания касания на этой странице")
        pose = self._stationary(m)
        p = U.to_ucs(self.frame, pose[:3])
        t, tolerance = self._contact(m)
        if not t or math.dist(p[:2], t) > tolerance:
            raise RuntimeError("Рука ушла с контрольной точки")
        if step is not None:
            target_z = round(p[2] + step, 10)  # round-trip through the rotated frame
            if abs(step) not in STEPS or not -MAX_Z <= target_z <= self.clearance+.01:
                raise RuntimeError("Шаг Z вне диапазона")
            p[2] = target_z
            self._prepare(m, pose, [("Ручной шаг Z", p, 2.)], "contact", manual_step=True)
        else:
            self._record(m, pose, p)
            self.index += 1
            try:
                self._advance(m)
            except Exception:
                m.stop("Не удалось подготовить отход")
                raise

    def hold(self, m, owner, direction, speed):
        """«Держать» в ожидании касания: MoveL по Z детали до предела (−6 мм или высота перехода), XY и
        ориентация те же. Страница повторяет команду каждые 100 мс; отпустили или нет повтора -- стоп."""
        if not self.active or owner != self.owner or not self.alive():
            raise RuntimeError("Нет активного ожидания касания на этой странице")
        if direction not in (-1, 1) or speed not in HOLD_SPEEDS:
            raise RuntimeError("Проверьте направление и скорость подвода")
        now = time.monotonic()
        if self.phase == "hold":
            if (direction, speed) == (self.hold_dir, self.hold_speed) and not self.hold_stopped and now <= self.hold_until:
                self.hold_until = now + HOLD_WATCHDOG
            return                                  # другое направление -- после остановки
        if self.phase != "wait":
            raise RuntimeError("Нет активного ожидания касания")
        if not m.arm.is_motion_done():
            return
        pose = self._stationary(m)
        p = U.to_ucs(self.frame, pose[:3])
        t, tolerance = self._contact(m)
        if not t or math.dist(p[:2], t) > tolerance:
            raise RuntimeError("Рука ушла с контрольной точки")
        z = -MAX_Z if direction < 0 else self.clearance
        if (z - p[2]) * direction <= .01:
            return                                  # уже на пределе
        dest = (*U.from_ucs(self.frame, [p[0], p[1], z]), *pose[3:6])
        joints = m.arm.read_joint_pose()
        solution = m.arm.inverse_kin(dest, joints, m._tcp())
        if solution is None or len(solution) != 6 or not np.isfinite(solution).all():
            raise RuntimeError("Подвод недоступен. Нет решения кинематики")
        v = min(speed, m.lin_vmax, m.limits_run["rapid"])
        until = now + HOLD_WATCHDOG

        def require_hold():
            # ИК и MoveL могут блокировать цикл. СТОП из HTTP-потока мог пройти раньше MoveL.
            if m.stop_requested():
                reason = "Подвод отменён. Нажат СТОП"
            elif not self.alive():
                reason = "Подвод отменён. Потеряна связь со страницей"
            elif time.monotonic() >= until:
                reason = "Подвод отменён. Истекло удержание кнопки"
            else:
                return
            m.stop(reason)
            raise RuntimeError(reason)

        require_hold()
        try:
            m.arm.move_to_pose(dest, speed_mm_s=v, acc_mm_s2=HOLD_ACC, radius_mm=0.)
        except RuntimeError as e:
            # 20018 -- ещё тормозит после прошлого отпускания, 49606 -- ещё едет: следующий повтор пройдёт
            if "code=20018" in str(e) or "code=49606" in str(e):
                require_hold()
                return
            m.stop(f"Ошибка подвода. {e}")
            raise
        require_hold()
        self.hold_rev = m.surface_rev
        self.hold_dir, self.hold_speed, self.hold_stopped = direction, speed, False
        self.hold_until = until
        self.sent = now
        self.deadline = now + 120.
        self.phase, self.label = "hold", "Подвод джойстиком"
        m.surface_rev += 1

    def release(self, m, owner):
        if owner == self.owner:
            if self.phase == "hold":
                self.hold_until = 0.
            elif self.phase == "wait":
                # Отпускание могло обогнать первый запрос на подвод.
                m.surface_rev += 1

    def _hold_tick(self, m, now):
        p = U.to_ucs(self.frame, m.pose[:3])
        t, tolerance = self._contact(m)
        if not t or math.dist(p[:2], t) > tolerance + .05 or not -MAX_Z - .5 <= p[2] <= self.clearance + .5:
            raise RuntimeError("Рука вышла из зоны касания. Обход отменён")
        if not self.hold_stopped and now > self.hold_until:
            m.arm.stop()
            self.hold_stopped, self.stopped_at = True, now
            return
        if now - self.sent < .2 or (self.hold_stopped and now - self.stopped_at < .2) or not m.arm.is_motion_done():
            return
        self.expected = tuple(m._working_pose())
        # После «держать» рука ещё доседает на сотые: допуск как у ожидания, касание пишется по факту.
        self.tol = WAIT_TOL
        self.step = False
        self.phase, self.label = "wait", "Ожидаю ручное касание"
        m.surface_rev += 1

    def _arrive(self, m):
        pose = self._stationary(m)
        m.surface_rev += 1
        if self.kind == "contact":
            # Командную точку уже проверили, теперь фиксируем фактическую позу один раз.
            self.expected = tuple(pose)
            self.tol = WAIT_TOL
            self.phase, self.label = "wait", "Ожидаю ручное касание"
        elif self.kind == "frame":
            self.phase, self.label = "scan", "Съёмка Ferret"
            self.deadline = time.monotonic()+35
            m.surface_scan()
        else:
            m.guide = None
            m.surface_notice = self.reason
            m.msg(self.reason or "Обход завершён. Проверьте карту Z", "warn" if self.reason else "info")

    def _begin_recheck(self, m, now, drift):
        # Only a stationary automatic UCS walk may pause for a borderline
        # measurement. Neither the accepted tolerance nor the reference moves.
        if not (self.recheck_setup_pose and self.tol in (POSE_TOL, WAIT_TOL, STEP_TOL) and self.tol < drift <= self.tol + .05):
            return False
        self.recheck_tol = self.tol
        self.resume_at = self.phase, self.label
        self.phase, self.label = "verify", "Перепроверяю остановку. Отпустите подвод"
        self.recheck_until = now + .5
        self.recheck_left, self.good_samples = 4, 0
        m.surface_rev += 1
        return True

    def _recheck(self, m, now):
        drift = math.dist(m.pose[:3], self.expected[:3])
        tol = self.recheck_tol
        if not m.arm.is_motion_done() or drift > tol + .05 or now > self.recheck_until:
            raise RuntimeError(f"Положение нестабильно. Смещение {drift:.3f} мм, допуск {tol:g} мм. Обход отменён")
        self.recheck_left -= 1
        self.good_samples = self.good_samples + 1 if drift <= tol else 0
        if self.good_samples == 2:
            self.phase, self.label = self.resume_at
            m.surface_rev += 1
        elif not self.recheck_left:
            raise RuntimeError(f"Не подтверждена остановка на этапе «{self.resume_at[1]}». "
                               f"Смещение {drift:.3f} мм, допуск {tol:g} мм. Обход отменён")

    def tick(self, m):
        now = time.monotonic()
        self._require_link(m)
        state = m.arm.read_state()
        if (state.error or state.emergency_stop or getattr(state, "light_curtain_tripped", False)
                or getattr(state, "paused", False) or not getattr(state, "enabled", True)):
            raise RuntimeError("Контроллер не готов к движению")
        C.require_orientation(m.pose, self.rpy)
        if self.phase == "armed":
            if self.paired:
                self._advance(m)
            return
        if self.phase == "verify":
            self._recheck(m, now)
            return
        if self.phase == "wait":
            drift = math.dist(m.pose[:3], self.expected[:3])
            stopped = m.arm.is_motion_done()
            if stopped and self._begin_recheck(m, now, drift):
                return
            if drift > WAIT_TOL or not stopped:
                raise RuntimeError(f"Внешнее движение во время ожидания. Точка {self.index+1}, "
                                   f"смещение {drift:.3f} мм, допуск {WAIT_TOL:g} мм. Обход отменён")
            return
        if self.phase == "hold":
            self._hold_tick(m, now)
            return
        if now > self.deadline:
            raise RuntimeError("Истекло время этапа обхода")
        if self.phase == "scan":
            if not m.scanning:
                if m.capture_error or m.survey.error:
                    raise RuntimeError(m.capture_error or m.survey.error)
                self.index += 1
                self._advance(m)
            return
        if self.phase == "check":
            budget_start = time.monotonic()
            try:
                for _ in range(32):
                    if m.stop_requested() or time.monotonic()-budget_start > .045:
                        return
                    next(self.check)
                return
            except StopIteration as result:
                if result.value["worst"] != "ok":
                    raise RuntimeError("Переход отклонён. " + result.value["issues"][0][1])
            self.phase = "send"
        if self.phase == "moving":
            if now-self.sent < SETTLE or not m.arm.is_motion_done():
                return
            if self._begin_recheck(m, now, math.dist(m.pose[:3], self.expected[:3])):
                return
            pose = self._stationary(m)
            if self.step:
                # Шаг должен быть виден по Z детали точнее, чем общий допуск: невыполненный шаг 0,1 мм -- СТОП.
                a, b = U.to_ucs(self.frame, pose[:3]), U.to_ucs(self.frame, self.expected[:3])
                if abs(a[2] - b[2]) > STEP_Z_TOL:
                    raise RuntimeError(f"Ручной шаг Z не подтверждён: по Z {a[2] - b[2]:+.3f} мм от цели "
                                       f"(допуск {STEP_Z_TOL:g} мм). Обход отменён")
            self.phase = "send"
            return
        if not self.route:
            self._arrive(m)
            return
        dest, speed, self.label = self.route.pop(0)
        actual = self._stationary(m)
        if not self.alive() or m.stop_requested():
            raise RuntimeError("Переход отменён")
        m.arm.move_to_pose(dest, speed_mm_s=speed, acc_mm_s2=WALK_ACC, radius_mm=0.)
        # A concurrent STOP can race the controller's blocking MoveL call.
        if m.stop_requested() or not self.alive():
            raise RuntimeError("Обход прерван при отправке движения")
        self.sent = time.monotonic()
        pct = 100 if getattr(m, "_walk_ovr", False) else m._speed_pct
        self.deadline = self.sent + 5. + math.dist(dest[:3], actual[:3])/speed * 100/max(1, pct) * 2
        self.tol = STEP_TOL if self.step else POSE_TOL
        self.expected, self.phase = dest, "moving"
