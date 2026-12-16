"""One stationary observation, independent of the UCS and of the surface scan."""
import math
import threading
import time
from concurrent.futures import Future

from rawshan.processes.milling import check, surface_camera


class StockCapture:
    """Only the mill service thread publishes results. A cancelled worker cannot publish."""
    def __init__(self):
        self._rev = time.time_ns() // 1000
        self._pending = None
        self.image = None
        self.status = {}

    @property
    def busy(self):
        return self._pending is not None

    def _publish(self, *, jpeg=None, **status):
        self._rev += 1
        self.image = (self._rev, jpeg) if jpeg else None
        self.status = dict(rev=self._rev, busy=self.busy, image=bool(jpeg), **status)

    def reject(self, error):
        self._publish(error=error)

    def cancel(self, reason="Съёмка отменена"):
        if self.busy:
            self._pending[0].set()
            self._pending = None
            self.reject(reason)

    @staticmethod
    def _stationary(m):
        if m.arm is None:
            return None
        check.require_frame(m.arm)
        if not m.arm.is_motion_done():
            raise RuntimeError("Рука ещё движется")
        return m._read_pose()

    def start(self, m):
        if (self.busy or m.job or m.scanning or m.guide or m._check_job or m.stop_requested() or
                (m._capture_thread is not None and m._capture_thread.is_alive())):
            raise RuntimeError("Сначала завершите обход, движение, съёмку или проверку")
        pose = self._stationary(m)
        cancel, future = threading.Event(), Future()

        def worker():
            try:
                from rawshan.processes.milling import stock
                shot = surface_camera.capture(None, None, cancel, raw=True)
                if cancel.is_set():
                    return
                try:
                    if shot.blocked:
                        raise ValueError(shot.blocked)
                    report = dict(result=stock.detect(shot))
                    if pose is not None:
                        try:
                            from rawshan.calib.to_base import calibration
                            report["base"] = stock.base_hint(report["result"], pose, calibration())
                        except (ImportError, OSError, KeyError, TypeError, RuntimeError, ValueError):
                            report["base_error"] = "Оси базы недоступны. Проверьте hand-eye и привязку глубины"
                except (ValueError, RuntimeError) as exc:
                    report = dict(error=str(exc))
                future.set_result(dict(jpeg=shot.jpeg, info=shot.info, **report))
            except Exception as exc:
                future.set_exception(exc)

        m._capture_thread = threading.Thread(target=worker, daemon=True, name="mill-stock")
        m._capture_thread.start()
        self._pending = cancel, future, pose, time.monotonic() + 30
        self._publish()

    def poll(self, m):
        cancel, future, pose, deadline = self._pending
        try:
            if time.monotonic() > deadline or m.stop_requested():
                raise RuntimeError("Съёмка остановлена или превышено время ожидания Ferret")
            if pose is not None:
                # The service tick already read the current flange pose.
                if (m.arm is None or m.pose is None or not m.arm.is_motion_done() or
                        math.dist(m.pose[:3], pose[:3]) > .1):
                    raise RuntimeError("Рука сместилась во время съёмки")
                check.require_orientation(m.pose, pose[3:6])
            if not future.done():
                return
            report = future.result()
        except Exception as exc:
            self.cancel(f"Ferret. {exc}")
            return
        self._pending = None
        self._publish(**report)
