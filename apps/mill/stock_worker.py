"""One Ferret exposure and contour fit, isolated from the controller process on Windows."""
import base64
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time


CAPTURE_TIMEOUT = 29  # Shorter than the parent stock capture watchdog.

def observe(cancel):
    from rawshan.processes.milling import stock, surface_camera

    shot = surface_camera.capture(None, None, cancel, raw=True)
    if cancel.is_set():
        raise RuntimeError("Съёмка отменена")
    report = dict(jpeg=shot.jpeg, info=shot.info)
    try:
        if shot.blocked:
            raise ValueError(shot.blocked)
        report["result"] = stock.detect(shot)
    except (ValueError, RuntimeError) as exc:
        report["error"] = str(exc)
    return report


def _worker():
    # Keep SDK and OpenCV diagnostics out of the one-shot reply, including C stdout.
    with os.fdopen(os.dup(1), "wb") as channel:
        os.dup2(2, 1)
        try:
            report = observe(threading.Event())
            report["jpeg"] = base64.b64encode(report["jpeg"]).decode("ascii")
            data = json.dumps(report, allow_nan=False).encode()
        except Exception as exc:
            data = json.dumps({"failure": str(exc)[:1500]}).encode()
        channel.write(data)


def _invalid_number(value):
    raise ValueError(value)


def isolated(cancel):
    if cancel.is_set():
        raise RuntimeError("Съёмка отменена")
    command = [sys.executable, "-B", "-m", "apps.mill.stock_worker"]
    with subprocess.Popen(command, cwd=Path(__file__).resolve().parents[2],
                          stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE) as proc:
        try:
            deadline = time.monotonic() + CAPTURE_TIMEOUT
            while not cancel.is_set() and time.monotonic() < deadline:
                try:
                    output, _ = proc.communicate(timeout=.15)
                    break
                except subprocess.TimeoutExpired:
                    continue
            else:
                raise RuntimeError("Съёмка отменена" if cancel.is_set() else f"SDK не ответил за {CAPTURE_TIMEOUT:g} с")
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.communicate()
        if proc.returncode:
            raise RuntimeError(f"Процесс камеры завершился с кодом 0x{proc.returncode & 0xffffffff:08X}. "
                               "Закройте Creality Scan и проверьте Ferret-check.cmd без движения руки")
    try:
        report = json.loads(output, parse_constant=_invalid_number)
        if not isinstance(report, dict):
            raise ValueError()
        if "failure" in report:
            raise RuntimeError(report["failure"])
        if set(report) not in ({"jpeg", "info", "result"}, {"jpeg", "info", "error"}):
            raise ValueError()
        report["jpeg"] = base64.b64decode(report["jpeg"], validate=True)
        if not report["jpeg"]:
            raise ValueError()
        json.dumps({k: v for k, v in report.items() if k != "jpeg"}, allow_nan=False)
        return report
    except (TypeError, ValueError) as exc:
        raise RuntimeError("Процесс камеры вернул повреждённый ответ. Кадр отброшен") from exc


if __name__ == "__main__":
    _worker()
