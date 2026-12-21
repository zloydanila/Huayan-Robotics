"""One stationary ChArUco measurement in a killable SDK process. No robot connection."""
import json
from pathlib import Path
import subprocess
import sys
import time

import cv2
import numpy as np

from rawshan.calib import board, calib_color, collect, solve
from rawshan.calib.auto_board import center
from rawshan.core.paths import REPO


def measure(cam, base):
    K, dist = calib_color.load()
    ci = cam.intrinsics
    started = time.monotonic()
    while time.monotonic() - started < 10:
        f = cam.read(timeout_ms=400)
        if f is not None and time.monotonic() - started > 2:
            break
    else:
        raise RuntimeError("Нет синхронных кадров цвета и глубины за 10 секунд")
    img = f.color_bgr
    found = board.detect(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), K, dist)
    preview = lambda: cv2.imwrite(str(base)+".jpg", cv2.resize(img, (640, 400)))
    preview()
    if found is None:
        raise ValueError("Не видна доска ChArUco 12 × 9. Проверьте размер маркеров, блики и резкость")
    t, n, err = found
    depth = collect.average_depth(cam, f.depth_mm)
    last = cam.read(timeout_ms=600)
    end = None if last is None else board.detect(cv2.cvtColor(last.color_bgr, cv2.COLOR_BGR2GRAY), K, dist)
    if (end is None or end[1] < collect.MIN_CORNERS or end[2] > collect.MAX_ERR_PX
            or np.linalg.norm(center(t)-center(end[0])) > 1.
            or solve.angle_deg(t[:3, :3], end[0][:3, :3]) > .5):
        raise ValueError("Мишень неустойчива или потеряна во время съёмки")
    share = collect.depth_on_board(depth, t, ci)
    np.save(str(base)+"_depth.npy", depth)
    from rawshan.calib.color_depth import board_outline_mm
    pts = cv2.projectPoints(board_outline_mm(), cv2.Rodrigues(t[:3, :3])[0], t[:3, 3].copy(), K, dist)[0]
    cv2.polylines(img, [pts.astype(np.int32)], True, (146, 219, 46), 4)
    preview()
    return dict(T_cam_board=t.tolist(), corners=int(n), err_px=float(err), share=float(share),
                intr={k: float(getattr(ci, k)) for k in ("fx", "fy", "cx", "cy", "width", "height")})


def worker(base):
    try:
        from rawshan.hw.camera.ferret_camera import FerretCamera
        cam = FerretCamera(enable_imu=False, require_single=True)
        try:
            result = measure(cam, base)
        finally:
            cam.stop()
        data = json.dumps(result, allow_nan=False)
    except Exception as exc:
        data = json.dumps(dict(error=str(exc)[:300]))
    base.with_suffix(".json").write_text(data, encoding="utf-8")


def capture(folder, number, cancel):
    base = Path(folder) / f"pose_{number:02d}"
    if cancel.is_set():
        raise RuntimeError("Съёмка отменена")
    with subprocess.Popen([sys.executable, "-m", "rawshan.calib.auto_capture", str(base)],
                          cwd=REPO, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL) as p:
        try:
            end = time.monotonic() + 26.
            while p.poll() is None:
                if cancel.wait(.06) or time.monotonic() > end:
                    raise RuntimeError("Ferret не завершила снимок или съёмка отменена")
            if p.returncode or not base.with_suffix(".json").exists():
                raise RuntimeError("Процесс Ferret завершился без снимка. Проверьте USB и драйвер")
        finally:
            if p.poll() is None:
                p.kill()
    data = json.loads(base.with_suffix(".json").read_text(encoding="utf-8"))
    if "error" in data:
        raise RuntimeError(data["error"])
    return data


if __name__ == "__main__":
    worker(Path(sys.argv[1]))
