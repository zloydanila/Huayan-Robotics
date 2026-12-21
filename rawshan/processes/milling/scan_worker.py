"""Однократная съёмка Ferret на Windows. Только SDK, без подключения к контроллеру."""
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time

import numpy as np

from rawshan.hw.camera.intrinsics import Intrinsics

# Основной поток отдельно проверяет время съёмки, неподвижность и связь с панелью.
TIMEOUT = 29.


def _worker():
    # SDK пишет сообщения в stdout, в том числе из нативного кода.
    with os.fdopen(os.dup(1), "wb") as channel:
        os.dup2(2, 1)
        try:
            from rawshan.processes.milling import surface_camera
            shot = surface_camera.capture(None, None, threading.Event(), raw=True)
            k = shot.intr
            meta = dict(width=int(k.width), height=int(k.height), fx=float(k.fx), fy=float(k.fy),
                        cx=float(k.cx), cy=float(k.cy), info=shot.info, blocked=shot.blocked)
            data = io.BytesIO()
            np.savez(data, meta=json.dumps(meta, allow_nan=False), depth=shot.depth,
                     preview=np.frombuffer(shot.jpeg, dtype=np.uint8))
            payload = data.getvalue()
        except Exception as exc:
            payload = b"ERR " + str(exc)[:1200].encode("utf-8", errors="replace")
        channel.write(payload)


def _decode(data, transform):
    from rawshan.processes.milling.surface_camera import Shot
    if data.startswith(b"ERR "):
        raise RuntimeError(data[4:].decode("utf-8", errors="replace") or "Ошибка SDK Ferret")
    try:
        if not data.startswith(b"PK\x03\x04"):
            raise ValueError()
        with np.load(io.BytesIO(data), allow_pickle=False) as reply:
            meta = json.loads(reply["meta"].item())
            depth, preview = reply["depth"], reply["preview"]
        info, blocked = meta.pop("info"), meta.pop("blocked")
        k = Intrinsics(**meta)
        if (not isinstance(info, str) or not isinstance(blocked, str) or
                type(k.height) is not int or type(k.width) is not int or
                min(k.width, k.height) < 1 or depth.shape != (k.height, k.width) or
                depth.dtype != np.float32 or not np.isfinite(depth).all() or
                not np.isfinite([k.fx, k.fy, k.cx, k.cy]).all() or min(k.fx, k.fy) <= 0 or
                not 0 <= k.cx < k.width or not 0 <= k.cy < k.height or
                preview.dtype != np.uint8 or preview.ndim != 1 or not preview.size):
            raise ValueError()
        return Shot(depth, k, transform, preview.tobytes(), info=info, blocked=blocked)
    except Exception as exc:
        raise RuntimeError("Повреждённый ответ процесса Ferret. Кадр отброшен") from exc


def isolated(cancel, transform):
    """Привязка остаётся у родителя. Драйвер не может захватить GIL процесса руки."""
    if cancel.is_set():
        raise RuntimeError("Съёмка отменена")
    cmd = [sys.executable, "-B", "-m", "rawshan.processes.milling.scan_worker"]
    with subprocess.Popen(cmd, cwd=Path(__file__).resolve().parents[3], stdin=subprocess.DEVNULL,
                          stdout=subprocess.PIPE, stderr=subprocess.DEVNULL) as proc:
        try:
            deadline = time.monotonic() + TIMEOUT
            while not cancel.is_set():
                if time.monotonic() >= deadline:
                    raise RuntimeError(f"Процесс Ferret не ответил за {TIMEOUT:g} с")
                try:
                    data, _ = proc.communicate(timeout=.15)
                    break
                except subprocess.TimeoutExpired:
                    continue
            if cancel.is_set():
                raise RuntimeError("Съёмка отменена")
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.communicate()
        if proc.returncode:
            raise RuntimeError(f"Процесс Ferret завершился с кодом 0x{proc.returncode & 0xffffffff:08X}")
    return _decode(data, transform)


if __name__ == "__main__":
    _worker()
