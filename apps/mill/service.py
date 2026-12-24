"""Сервис фрезеровщика: свой поток управления рукой, Ferret по запросу. Страница шлёт команды и heartbeat,
поток подключается к контроллеру, крутит machine.tick() и отдаёт снимок состояния."""
import collections
import logging
from functools import lru_cache
from pathlib import Path
import subprocess
import os
import queue
import threading
import uuid
import time

import numpy as np

from apps.mill import calibration
from apps.mill import level
from apps.mill.stock_capture import StockCapture

from rawshan.core import paths
from rawshan.hw.arm.elfin_arm import ElfinArm, ElfinError
from rawshan.processes.milling import ucs as U, tuning
from rawshan.processes.milling.machine import Machine, COMMANDS

log = logging.getLogger("rawshan.mill")
TICK_S = 0.05               # такт 20 раз в секунду
CHECK_TICK_S = 0.005        # пауза, пока есть расчёты потока ServoEsJ
HEARTBEAT_TIMEOUT_S = 2.0   # страница молчит дольше -- СТОП (если рука движется)

# джог: «держу кнопку» -- страница повторяет jog каждые 100 мс, SpeedL сам остановит руку через JOG_WATCHDOG_S
JOG_WATCHDOG_S = 0.3
JOG_SPEED = (1.0, 50.0)     # мм/с
JOG_STEP = (0.01, 50.0)     # мм за одно нажатие
ORIENT_FIX_MIN_DEG = 0.02   # после «держать» фланец уплыл больше -- довернуть к углам точки 1 / «перпендикулярно детали»
ORIENT_FIX_MAX_DEG = 3.0    # больше -- повернули нарочно, сам не доворачиваю
ORIENT_FIX_DELAY_S = 0.5    # доворот не раньше, чем через столько после отпускания: контроллер ещё тормозит
                            # (RobotStopping, MoveL -> 20018); 20018 -- повтор, до ORIENT_FIX_TRIES раз
ORIENT_FIX_TRIES = 10
JOG_DIRS = {"x+": (0, 1), "x-": (0, -1), "y+": (1, 1), "y-": (1, -1), "z+": (2, 1), "z-": (2, -1)}
# команды самого сервиса (не станка): имя -> аргументы (сервер пропускает только их)
SERVICE_COMMANDS = {"tune": {"period_ms"}, "use_tuning": {"period_ms", "profile", "token"},
                    "connect": set(), "disconnect": set(), "stock_capture": set(),
                    "jog": {"dir", "speed", "frame"},         # frame 0 -- оси базы, 1 -- оси детали (UCS)
                    "jog_step": {"dir", "dist", "speed", "frame"},
                    "jog_stop": set()}
# Два одинаковых запроса, пока первый ещё в очереди/обработке, не являются
# подтверждением дальнего хода. К «держать» это не относится: там идёт поток.
SERVICE_COMMANDS.update(calibration.COMMANDS)
SERVICE_COMMANDS.update(level.COMMANDS)
SINGLE_COMMANDS = {*calibration.COMMANDS, *level.COMMANDS, "ucs_camera", "run", "check", "ucs_goto", "resume", "pause", "ucs_point", "stock_capture", "surface_shift",
                   "surface_extend", "surface_expand", "surface_extend_start"}


@lru_cache(maxsize=1)
def server_revision():
    """Capture once at startup. A git pull on disk cannot upgrade the live process."""
    root = Path(__file__).resolve().parents[2]
    if (root / ".git").exists():
        try:
            value = subprocess.run(["git", "rev-parse", "--short=8", "HEAD"], cwd=root,
                                   capture_output=True, timeout=1, check=True).stdout.decode("ascii").strip()
            if 8 <= len(value) <= 40 and all(c in "0123456789abcdef" for c in value):
                return value
        except (OSError, UnicodeError, subprocess.SubprocessError):
            pass
    return None


class MillService:
    def __init__(self, host="192.168.157.2", port=10003, store_file=None):
        self.host, self.port = host, port
        self.arm = None
        self.status = "disconnected"          # disconnected | connecting | ready | error
        self.messages = collections.deque(maxlen=50)
        self.machine = Machine(None, self.msg, store_file or paths.calib_file("milling.json"))
        self.machine.build["revision"] = server_revision()
        self.machine.trace_root = os.path.join(paths.MILLING_DIR, "telemetry")
        self.machine.recent_messages = lambda: list(self.messages)
        self.stock = StockCapture()
        self.level = level.LevelAlign()
        self.calib = calibration.Wizard()
        self._cmds = queue.Queue()
        self._generation = 0
        self._command_lock = threading.Lock()
        self._pending = set()
        self._stopping = threading.Event()
        self.machine.stop_requested = self._stopping.is_set
        self._lock = threading.Lock()
        self._snapshot = {}
        self._last_heartbeat = time.monotonic()
        self._jog_until = 0.0                 # непрерывный джог жив до этого момента
        self._orient_fix = False              # после «держать» -- довернуть фланец к углам джойстика (jog_rpy)
        self._orient_at = 0.0                 # не раньше этого момента
        self._orient_tries = 0
        self._tune = None
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    # --- то, что зовёт сервер --------------------------------------------------
    def command(self, name, **kw):
        with self._command_lock:
            if name == "stop":
                self._stopping.set()
                self._generation += 1
            if self._stopping.is_set() and name not in ("stop", "disconnect", "jog_stop"):
                return False
            if (self.calib.busy and name not in calibration.COMMANDS
                    and name not in ("stop", "disconnect", "jog_stop")):
                return False
            if name in SINGLE_COMMANDS:
                key = (self._generation, name)
                if key in self._pending:
                    return False
                self._pending.add(key)
            self._cmds.put((self._generation, name, kw))
        if name == "stop":
            self._halt()
        return True

    def _halt(self):
        arm = self.arm
        if arm is not None:
            try:
                arm.stop()
            except Exception:
                log.exception("Immediate stop failed")

    def heartbeat(self, owner=None):
        self._last_heartbeat = time.monotonic()
        if hasattr(self, "calib"):
            self.calib.heartbeat(owner)
        guide = self.machine.guide
        if guide:
            guide.heartbeat(owner)

    def snapshot(self):
        with self._lock:
            return dict(self._snapshot)

    def shutdown(self):
        self._running = False
        self._stopping.set()
        self._halt()
        self._thread.join(timeout=3)
        if not self._thread.is_alive() and self.machine.trace:
            self.machine._trace_end("shutdown")
            self.machine.trace.worker.join(timeout=3)

    # --- внутри ------------------------------------------------------------------
    def msg(self, text, level="info"):
        log.info(text)
        self.messages.append(dict(t=time.strftime("%H:%M:%S"), level=level, text=text))
        if hasattr(self, "machine"):
            self.machine._record("message", level=level, text=text)

    def _loop(self):
        while self._running:
            self._handle_commands()
            if self.status == "ready" and not self._stopping.is_set():
                try:
                    self._watchdog()
                    if self.calib.active:
                        self.calib.tick(self.machine)
                    else:
                        self.machine.tick(jogging=bool(self._jog_until or self._orient_fix))
                except Exception as exc:
                    if self.calib.active:
                        self._stop_after_error(f"Калибровка Ferret. {exc}")
                    elif isinstance(exc, ElfinError):
                        self.msg(f"Ошибка робота: {exc}", "error")
                        self._stop_after_error("ошибка робота")
                    else:
                        log.exception("tick failed")
                        self.msg(f"Внутренняя ошибка: {exc}", "error")
                        if self.machine.guiding or self.machine.job is not None:
                            self._stop_after_error("внутренняя ошибка")
            if self.stock.busy:
                self.stock.poll(self.machine)
            if self.level.busy:
                self.level.poll(self.machine)
            self._update_snapshot()
            # После порции IK возвращаемся к очереди команд и watchdog. Не пропускаем
            # опрос позы, публикацию состояния или интервалы ReadServoEsJState.
            if (self.status == "ready" and not self._stopping.is_set()
                    and (self.machine._check_job is not None or self.machine.servo_fast_pending)):
                continue
            time.sleep(CHECK_TICK_S if self.machine.calculation_pending else TICK_S)
        self._disconnect()

    def _stop_after_error(self, reason):
        self.calib.abort(reason)
        try:
            self.machine.abort(reason)
        except Exception as e:
            self.msg(f"СТОП не подтверждён: {e}. Подключение сброшено", "error")
            self._disconnect()

    def _current_trial(self):
        t = self._tune
        m = self.machine
        if not t:
            return None
        if (m.check is not t["check"] or self.status != "ready" or m.job or m.guide or m.scanning
                or m._check_job or m._speed_pct != t["pct"] or m._store.get("mode") != "servo"
                or m.pose is None or np.max(np.abs(np.subtract(m.pose, t["pose"]))) > .2
                or self._jog_until or self._orient_fix or t["generation"] != self._generation):
            t["cancel"].set()
        return None if t["cancel"].is_set() else t["state"]

    def _parameters(self, name, period_ms, profile=None, token=None):
        m = self.machine
        if (period_ms not in (10, 20) or self.status != "ready" or self._jog_until
                or self._orient_fix or self._stopping.is_set()):
            raise RuntimeError("Для подбора нужна остановленная рука и выбранный период")
        if self._tune and self._tune["thread"].is_alive():
            raise RuntimeError("Подбор ещё идёт")
        args = m.tuning_input(period_ms)
        if name == "use_tuning":
            trial = self._current_trial()
            if (not trial or not trial.get("best") or trial["token"] != token or
                    trial["period_ms"] != period_ms or profile not in tuning.BUDGETS):
                raise RuntimeError("Устаревший подбор. Рассчитайте заново")
            if m._parse()[1] != args[1]:
                raise RuntimeError("Файл изменился. Проверьте программу")
            choice = trial["rows"][trial["best"][profile]]
            # No override call, no motion and no automatic restart. Require a new check.
            m.set_limits(acc=choice["acc"])
            m._speed_pct = choice["pct"]
            m._changed()
            m.msg("Параметры потока выбраны. Повторите проверку траектории")
            return
        from copy import deepcopy
        args = deepcopy(args)
        t = dict(check=m.check, pct=m._speed_pct, pose=tuple(m.pose), generation=self._generation,
                 cancel=threading.Event(), state=dict(busy=True, period_ms=period_ms))

        def worker():
            try:
                result = tuning.recommend(*args, cancel=t["cancel"].is_set)
                if result:
                    t["state"] = dict(result, token=uuid.uuid4().hex)
            except Exception as exc:
                t["state"] = dict(error=str(exc), period_ms=period_ms)

        t["thread"] = threading.Thread(target=worker, daemon=True, name="servo-tuning")
        self._tune = t
        t["thread"].start()

    def _handle_commands(self):
        while True:
            try:
                generation, name, kw = self._cmds.get_nowait()
            except queue.Empty:
                return
            if not self._running:
                return
            try:
                if generation != self._generation and name != "disconnect":
                    continue
                axes_rev = kw.pop("axes_rev", None)
                if axes_rev is not None and axes_rev != self.machine.axes_rev:
                    raise RuntimeError("Оси детали изменились. Сверьте направление и нажмите заново")
                if name in ("surface_shift", "surface_extend", "surface_extend_start", "surface_expand") and (
                        self._jog_until or self._orient_fix or self._stopping.is_set()):
                    raise RuntimeError("Отпустите джойстик и дождитесь полной остановки перед сменой нуля")
                if name in ("part_frame", "ucs_load", "ucs_tool", "tool_axis_from_points", "ucs_point_clear",
                            "tool_axis", "tool_axis_down") and (self._jog_until or self._orient_fix):
                    raise RuntimeError("Отпустите джойстик и дождитесь полной остановки перед сменой осей")
                if self.stock.busy and name not in ("stop", "disconnect", "jog_stop"):
                    raise RuntimeError("Дождитесь распознавания заготовки или нажмите СТОП")
                if self.level.busy and name not in ("stop", "disconnect", "jog_stop"):
                    raise RuntimeError("Дождитесь выравнивания по поверхности или нажмите СТОП")
                if self.calib.busy and name not in (*calibration.COMMANDS, "stop", "disconnect", "jog_stop"):
                    raise RuntimeError("Дождитесь завершения калибровки или нажмите СТОП")
                if name == "stop":
                    self.calib.abort("Получен СТОП. Автопродолжения нет")
                    self.stock.cancel()
                    self.level.cancel("Получен СТОП. Выравнивание прервано")
                    self._jog_until = 0.0
                    self._orient_fix = False
                    self.machine.stop()
                elif name == "connect":
                    self._connect()
                elif name == "disconnect":
                    self._disconnect()
                elif name in calibration.COMMANDS:
                    if self.status != "ready" or self._jog_until or self._orient_fix or self._stopping.is_set():
                        raise RuntimeError("Нужно подключение и полная остановка руки")
                    self.calib.command(self.machine, name, kw)
                    self.msg("Ferret. " + self.calib.label)
                elif name == "stock_capture":
                    if self._jog_until or self._orient_fix or self._stopping.is_set():
                        raise RuntimeError("Дождитесь полной остановки руки")
                    self.stock.start(self.machine)
                elif name in level.COMMANDS:
                    if self.status != "ready" or self._jog_until or self._orient_fix or self._stopping.is_set():
                        raise RuntimeError("Нужно подключение и полная остановка руки")
                    if name == "level_measure":
                        self.level.measure(self.machine)
                    else:
                        self.level.turn(self.machine, kw["rev"])
                elif name in ("jog", "jog_step", "jog_stop"):
                    getattr(self, "_" + name)(**kw)
                elif name in ("tune", "use_tuning"):
                    self._parameters(name, **kw)
                elif name in COMMANDS:
                    if name == "run" and self._tune and self._tune["thread"].is_alive():
                        raise RuntimeError("Дождитесь завершения подбора")
                    if self.status != "ready" and name not in ("program", "zero_reset", "limits", "tool_axis", "ucs_point_clear",
                                                               "ucs_save", "ucs_load", "ucs_delete", "speed"):
                        raise RuntimeError("сначала подключитесь к роботу")
                    if name == "check" and self.machine._check_job is not None:
                        raise RuntimeError("проверка уже идёт")
                    if name == "mode" and self.machine.job is not None:
                        raise RuntimeError("смените режим после остановки программы")
                    expected = kw.pop("expected", None)
                    if expected is not None:
                        if expected["program"] != self.machine.program:
                            raise RuntimeError("выбранная программа изменилась, откройте её заново")
                        if name == "run" and (expected["mode"] != self.machine._store.get("mode", "queue") or
                                              expected["digest"] != (self.machine.check or {}).get("digest")):
                            raise RuntimeError("режим или проверка изменились, проверьте программу заново")
                        if name != "run" and expected["digest"] != self.machine.ucs_targets().get("digest"):
                            raise RuntimeError("файл программы изменён, откройте его заново")
                    if name in ("run", "check", "ucs_goto", "ucs_point", "zero_xy", "zero_here", "surface_scan", "surface_touch",
                                "surface_setup", "surface_setup_start", "surface_plan", "surface_control", "surface_start",
                                "surface_adaptive", "surface_rescan", "surface_verify"):
                        self._jog_halt()
                    if (name in ("surface_next", "surface_step", "surface_hold")
                            and kw.get("rev") != self.machine.surface_rev):
                        # Late repetitions after release/limit, or a button pressed
                        # just before an abort, must not hide the original STOP.
                        guide = self.machine.guide
                        if not guide and self.machine.surface_notice:
                            continue
                        if guide and guide.active and kw.get("owner") == guide.owner and (
                                guide.phase == "verify" or (name == "surface_hold" and guide.phase == "wait")):
                            continue
                    self.machine.command(name, **kw)
                else:
                    raise RuntimeError(f"неизвестная команда {name}")
            except ElfinError as e:
                self.msg(f"Ошибка робота: {e}", "error")
                self._halt()
                self._disconnect()
            except (RuntimeError, ValueError, TypeError, OverflowError) as e:
                if name == "stop":
                    self.msg(f"СТОП не подтверждён: {e}. Подключение сброшено", "error")
                    self._disconnect()
                    continue
                if name.startswith("surface_"):
                    self.machine.surface_notice = str(e)
                if name in level.COMMANDS and not self.level.busy:
                    self.level.reject(str(e))
                if name == "stock_capture" and not self.stock.busy:
                    self.stock.reject(str(e))
                self.msg(f"«{name}» не выполнена: {e}", "warn")
            except Exception:
                log.exception("Command failed: %s", name)
                self._halt()
                self._disconnect()
                self.msg(f"Сбой команды «{name}». Подключение сброшено", "error")
            finally:
                with self._command_lock:
                    self._pending.discard((generation, name))
                    if name == "stop" and self._running and generation == self._generation:
                        self._stopping.clear()

    # --- джог -------------------------------------------------------------------------
    def _jog_vector(self, dir, frame):
        """Направление (единичный вектор в базе) для кнопки dir: оси базы или оси детали (UCS)."""
        if dir not in JOG_DIRS:
            raise RuntimeError(f"направление джога: {', '.join(JOG_DIRS)}")
        axis, sign = JOG_DIRS[dir]
        if frame not in (0, 1):
            raise RuntimeError("укажите оси базы или детали")
        if frame == 1:                       # UCS, а до неё -- оси «Фреза перпендикулярно детали»
            return axis, sign, sign * self.machine.jog_axes(self.machine.pose)[:, axis]
        e = np.zeros(3)
        e[axis] = sign
        return axis, sign, e

    def _jog_ready(self):
        if self.status != "ready" or self.arm is None:
            raise RuntimeError("сначала подключитесь к роботу")
        if self.machine.scanning or self.machine.guiding:
            raise RuntimeError("Во время обхода и съёмки джог недоступен")
        if self.machine.job is not None or self.machine._check_job is not None or self._stopping.is_set():
            raise RuntimeError("Идёт программа, проверка или остановка. Джог недоступен")

    def _jog(self, dir="", speed=10.0, frame=0):
        """Один тик «держу кнопку»: SpeedL на JOG_WATCHDOG_S. Отпустили / связь пропала -- рука встаёт сама."""
        self._jog_ready()
        self._orient_fix = False
        axis, sign, v = self._jog_vector(dir, frame)
        sp = min(JOG_SPEED[1], max(JOG_SPEED[0], float(speed)))
        self.heartbeat()
        self._jog_until = time.monotonic() + JOG_WATCHDOG_S + 0.1
        try:
            if int(frame or 0) == 1:
                self.arm.set_speed_vector({i: float(v[i]) * sp for i in range(3) if abs(v[i]) > 1e-6},
                                          runtime_s=JOG_WATCHDOG_S)
            else:
                self.arm.set_speed_along_axis(axis, sign * sp, runtime_s=JOG_WATCHDOG_S)
        except ElfinError as e:
            # 20018 -- рука ещё тормозит после прошлого отпускания; 49606 -- ещё едет (шаг или доворот ориентации):
            # следующий тик пройдёт, когда она встанет
            if "code=20018" in str(e) or "code=49606" in str(e):
                return
            raise

    def _jog_step(self, dir="", dist=1.0, speed=10.0, frame=0):
        """Шаг на dist мм (MoveL). Ориентация -- углы джойстика (точка 1 / «перпендикулярно детали»): шаг заодно
        убирает уплывший поворот; без них -- текущая."""
        self._jog_ready()
        self._orient_fix = False
        _axis, _sign, v = self._jog_vector(dir, frame)
        d = min(JOG_STEP[1], max(JOG_STEP[0], float(dist)))
        sp = min(JOG_SPEED[1], max(JOG_SPEED[0], float(speed)))
        if not self.arm.is_motion_done():
            raise RuntimeError("рука ещё едет")
        p = list(self.arm.read_tcp_pose().as_tuple())
        for i in range(3):
            p[i] += float(v[i]) * d
        ref = self._orient_ref(p)
        if ref is not None:
            p[3:6] = ref
        if self._stopping.is_set():
            return
        self.arm.move_to_pose(p, speed_mm_s=sp, acc_mm_s2=200.0)

    def _orient_ref(self, pose):
        """Углы, к которым джойстик возвращает фланец, или None. Ушло больше ORIENT_FIX_MAX_DEG -- фрезу повернули
        нарочно (пульт): не трогаю, говорю."""
        ref = self.machine.jog_rpy()
        if ref is None:
            return None
        from rawshan.scan.scan_region import rotation_diff_deg
        turn = rotation_diff_deg((0, 0, 0, *pose[3:6]), (0, 0, 0, *ref))
        if turn > ORIENT_FIX_MAX_DEG:
            raise RuntimeError(f"Фреза повёрнута на {turn:.1f}° от точки 1 / «перпендикулярно детали» -- сама не доверну. "
                               "Снимите точки заново")
        return list(ref)

    def _orient_arm(self):
        self._orient_fix, self._orient_tries = True, 0
        self._orient_at = time.monotonic() + ORIENT_FIX_DELAY_S

    def _orient_restore(self):
        """После отпускания «держать»: SpeedL понемногу уводит углы -- рука на месте доворачивается обратно."""
        if self._stopping.is_set() or time.monotonic() - self._last_heartbeat > HEARTBEAT_TIMEOUT_S \
                or self.machine.job is not None or self.machine._check_job is not None or self.machine.guiding \
                or self.machine.scanning:
            self._orient_fix = False          # пошла программа / обход -- не вмешиваюсь
            return
        if not self.arm.is_motion_done():
            return
        p = list(self.arm.read_tcp_pose().as_tuple())
        try:
            ref = self._orient_ref(p)
        except RuntimeError as e:
            self._orient_fix = False
            self.msg(str(e), "warn")
            return
        from rawshan.scan.scan_region import rotation_diff_deg
        if ref is None or rotation_diff_deg((0, 0, 0, *p[3:6]), (0, 0, 0, *ref)) <= ORIENT_FIX_MIN_DEG:
            self._orient_fix = False
            return
        try:
            if self._stopping.is_set():
                self._orient_fix = False
                return
            self.arm.move_to_pose([*p[:3], *ref], speed_mm_s=5.0, acc_mm_s2=100.0)
            self._orient_fix = False
        except ElfinError as e:
            self._orient_tries += 1
            if "code=20018" in str(e) and self._orient_tries < ORIENT_FIX_TRIES:
                self._orient_at = time.monotonic() + 0.2          # ещё тормозит -- чуть позже
                return
            self._orient_fix = False
            self.msg(f"Не удалось довернуть фрезу к углам точки 1: {e}. Перед касанием сделайте шаг джойстиком", "warn")

    def _jog_stop(self):
        self._jog_halt(restore=True)

    def _jog_halt(self, restore=False):
        self._orient_fix = False
        if self._jog_until and self.arm is not None and self.machine.job is None:
            self.arm.stop()
            if restore and not self._stopping.is_set():
                self._orient_arm()
        self._jog_until = 0.0

    def _connect(self):
        if self.status in ("ready", "connecting"):
            return
        self.status = "connecting"
        self._update_snapshot()
        try:
            self.msg(f"Подключение к Elfin {self.host}:{self.port}...")
            try:
                self.arm = ElfinArm(self.host, self.port)
            except ElfinError as e:
                if "39503" not in str(e):
                    raise
                # контроллер оборвал сессию сразу после подключения (бывает сразу после прошлой) -- повтор
                self.msg("Контроллер оборвал подключение, повтор через 3 с...", "warn")
                time.sleep(3.0)
                self.arm = ElfinArm(self.host, self.port)
            self.machine.on_connect(self.arm)
            self.status = "ready"
            self.heartbeat()
            self.msg(f"Робот подключён (связь: {getattr(self.arm, 'net_tuning', '?')})")
        except Exception as e:
            self.status = "error"
            self.msg(f"Не удалось подключиться: {e}", "error")
            self._disconnect(keep_status=True)

    def _disconnect(self, keep_status=False):
        self.calib.abort("Контроллер отключён. Автопродолжения нет")
        self.stock.cancel()
        self.level.cancel("Контроллер отключён")
        if self.arm is not None:
            try:
                self.arm.stop()
            except Exception:
                pass
            try:
                self.arm.close()
            except Exception:
                pass
            self.msg("Робот отключён")
        self._jog_until = 0.0
        self._orient_fix = False
        self.machine.on_disconnect()
        self.arm = None
        if not keep_status:
            self.status = "disconnected"

    def _watchdog(self):
        if self.machine.guiding and not self.machine.guide.alive():
            self.machine.stop(self.machine.guide.link_error())
        if self.machine.job is not None and time.monotonic() - self._last_heartbeat > HEARTBEAT_TIMEOUT_S:
            self._stop_after_error("страница пропала (нет связи с браузером)")
        if self._jog_until and time.monotonic() > self._jog_until:
            self._jog_until = 0.0             # кнопку отпустили или связь пропала: SpeedL уже остановил руку
            self._orient_fix = False
        if getattr(self, "_orient_fix", False) and not self._jog_until and time.monotonic() >= self._orient_at:
            self._orient_restore()

    def _update_snapshot(self):
        snap = dict(tuning=self._current_trial(), status=self.status, host=self.host, messages=list(self.messages)[-30:],
                    jogging=bool(self._jog_until), machine=self.machine.snapshot(), stock=self.stock.status, level=self.level.status,
                    calibration=self.calib.snapshot())
        with self._lock:
            self._snapshot = snap
