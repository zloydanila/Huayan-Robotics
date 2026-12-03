"""Сервис фрезеровщика: только рука (без камеры), свой поток. Страница шлёт команды и heartbeat,
поток подключается к контроллеру, крутит machine.tick() и отдаёт снимок состояния."""
import collections
import logging
import queue
import threading
import time

from rawshan.core import paths
from rawshan.hw.arm.elfin_arm import ElfinArm, ElfinError
from rawshan.processes.milling.machine import Machine, COMMANDS

log = logging.getLogger("rawshan.mill")
TICK_S = 0.05               # такт 20 раз в секунду
HEARTBEAT_TIMEOUT_S = 2.0   # страница молчит дольше -- СТОП (если рука движется)


class MillService:
    def __init__(self, host="192.168.157.2", port=10003):
        self.host, self.port = host, port
        self.arm = None
        self.status = "disconnected"          # disconnected | connecting | ready | error
        self.messages = collections.deque(maxlen=50)
        self.machine = Machine(None, self.msg, paths.calib_file("milling.json"))
        self._cmds = queue.Queue()
        self._lock = threading.Lock()
        self._snapshot = {}
        self._last_heartbeat = time.monotonic()
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    # --- то, что зовёт сервер --------------------------------------------------
    def command(self, name, **kw):
        self._cmds.put((name, kw))

    def heartbeat(self):
        self._last_heartbeat = time.monotonic()

    def snapshot(self):
        with self._lock:
            return dict(self._snapshot)

    def shutdown(self):
        self._running = False
        self._thread.join(timeout=3)

    # --- внутри ------------------------------------------------------------------
    def msg(self, text, level="info"):
        log.info(text)
        self.messages.append(dict(t=time.strftime("%H:%M:%S"), level=level, text=text))

    def _loop(self):
        while self._running:
            self._handle_commands()
            if self.status == "ready":
                try:
                    self._watchdog()
                    self.machine.tick()
                except ElfinError as e:
                    self.msg(f"Ошибка робота: {e}", "error")
                    self.machine.stop("ошибка робота")
                except Exception as e:          # поток не должен умирать молча
                    log.exception("tick failed")
                    self.msg(f"Внутренняя ошибка: {e}", "error")
            self._update_snapshot()
            time.sleep(TICK_S)
        self._disconnect()

    def _handle_commands(self):
        while True:
            try:
                name, kw = self._cmds.get_nowait()
            except queue.Empty:
                return
            try:
                if name == "connect":
                    self._connect()
                elif name == "disconnect":
                    self._disconnect()
                elif name in COMMANDS:
                    if self.status != "ready" and name not in ("program", "tool", "zero_reset",
                                                               "ucs_save", "ucs_load", "ucs_delete", "speed"):
                        raise RuntimeError("сначала подключитесь к роботу")
                    self.machine.command(name, **kw)
                else:
                    raise RuntimeError(f"неизвестная команда {name}")
            except RuntimeError as e:
                self.msg(f"«{name}» не выполнена: {e}", "warn")
            except ElfinError as e:
                self.msg(f"Ошибка робота: {e}", "error")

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
            self.msg("Робот подключён")
        except Exception as e:
            self.status = "error"
            self.msg(f"Не удалось подключиться: {e}", "error")
            self._disconnect(keep_status=True)

    def _disconnect(self, keep_status=False):
        if self.arm is not None:
            try:
                self.arm.stop()
            except Exception:
                pass
            try:
                self.arm.close()
            except Exception:
                pass
        self.machine.on_disconnect()
        self.arm = None
        if not keep_status:
            self.status = "disconnected"

    def _watchdog(self):
        moving = self.machine.job is not None   # TODO: + джог, когда появится
        if moving and time.monotonic() - self._last_heartbeat > HEARTBEAT_TIMEOUT_S:
            self.machine.stop("страница пропала (нет связи с браузером)")

    def _update_snapshot(self):
        snap = dict(status=self.status, host=self.host, messages=list(self.messages)[-20:],
                    machine=self.machine.snapshot())
        with self._lock:
            self._snapshot = snap