#!/bin/bash
set -eu
cd "$(dirname "$0")"
python=.venv-mac/bin/python
if [[ ! -x "$python" ]]; then
    common=$(git rev-parse --git-common-dir)
    python="$common/../.venv-mac/bin/python"
fi
if [[ ! -x "$python" ]]; then
    echo "Нет окружения Python. См. docs/mac.md"
    exit 1
fi
export PYTHONPATH="$PWD"
echo "Проверка Ferret без подключения к роботу. Не запускайте одновременно сканирование."
echo "Проверяю разрешение macOS для камеры…"
/usr/bin/swift - <<'SWIFT'
import AVFoundation
import Foundation

switch AVCaptureDevice.authorizationStatus(for: .video) {
case .notDetermined:
    let done = DispatchSemaphore(value: 0)
    AVCaptureDevice.requestAccess(for: .video) { granted in
        print(granted ? "Доступ разрешён." : "Доступ отклонён.")
        done.signal()
    }
    done.wait()
case .authorized:
    print("Доступ разрешён.")
default:
    print("Доступ запрещён или ограничен. Проверьте раздел Камера для Терминала.")
}
if AVCaptureDevice.authorizationStatus(for: .video) != .authorized { exit(1) }
SWIFT
echo "Проверяю ИК и глубину Ferret…"
"$python" - <<'PY'
import threading
import numpy as np
from rawshan.processes.milling.surface_camera import capture
try:
    shot = capture(None, None, threading.Event(), raw=True)
except Exception as exc:
    raise SystemExit(f"Ferret не получила кадр. {exc}")
good = shot.depth > 0
if not good.any() or not shot.jpeg:
    raise SystemExit("Нет устойчивой глубины или ИК-кадра")
print(f"Ferret OK. ИК-кадр получен. Устойчивых пикселей {100*good.mean():.1f}%. "
      f"Медиана глубины {np.median(shot.depth[good]):.1f} мм.")
PY
