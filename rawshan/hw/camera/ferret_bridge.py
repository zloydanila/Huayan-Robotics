"""Client for Ferret-service.command. No network, cached frames or executable data."""
import math
import os
from pathlib import Path
import socket
import stat
import struct
import sys
import time
from types import SimpleNamespace

import numpy as np

from rawshan.hw.camera.intrinsics import Intrinsics


def endpoint():
    if sys.platform != "darwin":
        return None
    path = Path(f"/private/tmp/rawshan-ferret-{os.getuid()}.sock")
    try:
        meta = path.lstat()
    except FileNotFoundError:
        return None
    if not stat.S_ISSOCK(meta.st_mode) or meta.st_uid != os.getuid() or meta.st_mode & 0o077:
        raise RuntimeError("Неверные права сокета Ferret")
    return str(path)


class Bridge:
    def __init__(self, path, cancel):
        self.path, self.cancel = path, cancel
        self.done = False
        self.deadline = time.monotonic()+24

    def _receive(self, size):
        data = bytearray()
        while len(data) < size:
            if self.cancel.is_set():
                raise RuntimeError("Съёмка отменена")
            if time.monotonic() > self.deadline:
                raise RuntimeError("Сервис Ferret не ответил за 24 с")
            try:
                block = self.conn.recv(size-len(data))
            except socket.timeout:
                continue
            if not block:
                raise RuntimeError("Сервис Ferret закрыл соединение. Перезапустите Ferret-service.command")
            data.extend(block)
        return data

    def _packet(self):
        tag, size, scale = struct.unpack("<cIf", self._receive(9))
        if tag == b"E" and size <= 2048:
            raise RuntimeError(self._receive(size).decode(errors="replace"))
        if size != {b"K":32, b"D":2048000, b"I":1024000, b"F":0}.get(tag):
            raise RuntimeError("Неверный пакет сервиса Ferret")
        return tag, self._receive(size), scale

    def __enter__(self):
        self.conn = socket.socket(socket.AF_UNIX)
        try:
            self.conn.settimeout(.2)
            self.conn.connect(self.path)
            self.conn.sendall(b"C")
            tag, data, _ = self._packet()
            if tag != b"K":
                raise RuntimeError("Нет параметров Ferret")
            k = struct.unpack("<4d", data)
            if not all(map(math.isfinite,k)) or min(k[:2]) <= 0 or not (0 <= k[2] < 1280 and 0 <= k[3] < 800):
                raise RuntimeError("Ошибка калибровки Ferret")
            self.intrinsics = Intrinsics(1280,800,*k)
            return self
        except BaseException:
            self.conn.close()
            raise

    def read(self, timeout_ms):
        tag, data, scale = self._packet()
        if tag == b"F":
            self.done = True
            return None
        if tag not in (b"D", b"I") or not math.isfinite(scale) or scale <= 0:
            raise RuntimeError("Неверный формат кадра Ferret")
        # Same horizontal flip and per-frame scale as FerretCamera.
        raw = np.frombuffer(data, dtype="<u2" if tag == b"D" else "u1").reshape(800,1280)[:,::-1]
        return SimpleNamespace(depth_mm=raw.astype(np.float32)*scale if tag == b"D" else None,
                               ir_gray=raw if tag == b"I" else None)

    def __exit__(self, *exc):
        try:
            if exc[0] is None and not self.done and self._packet()[0] != b"F":
                raise RuntimeError("Незавершённая серия Ferret")
        finally:
            self.conn.close()
