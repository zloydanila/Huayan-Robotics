#!/bin/bash
set -eu
cd "$(dirname "$0")"
python="$PWD/.venv-mac/bin/python"
if [[ ! -x "$python" ]]; then
    common=$(git rev-parse --path-format=absolute --git-common-dir)
    python="$common/../.venv-mac/bin/python"
fi
[[ -x "$python" ]] || { echo "Не найдено окружение .venv-mac"; exit 1; }
echo "Только Ferret USB. Закройте другие программы съёмки. Не запускайте сканирование."
echo "Разовый запуск Python и SDK камеры с правами администратора. Без робота и записи кадров."
echo "Для отмены нажмите Ctrl+C. Пароль Mac вводится в Терминале."
cd /
/usr/bin/sudo -k -H -- "$python" -I -B - <<'PY'
import time
import pyorbbecsdk as ob

ctx = ob.Context()
devices = ctx.query_devices()
if devices.get_count() != 1:
    raise SystemExit("Для теста нужна одна камера Ferret.")
dev = devices.get_device_by_index(0)
info = dev.get_device_info()
if (info.get_vid(), info.get_pid()) != (0x2bc5, 0x069c):
    raise SystemExit("Подключённое устройство не совпадает с проверяемой Ferret.")
config = ob.Config()
config.enable_video_stream(ob.OBStreamType.DEPTH_STREAM, 1280, 800, 30, ob.OBFormat.Y16)
config.enable_video_stream(ob.OBStreamType.IR_STREAM, 1280, 800, 30, ob.OBFormat.Y8)
pipe = ob.Pipeline(dev)
pipe.start(config)
try:
    end = time.monotonic() + 12
    depth = ir = 0
    while time.monotonic() < end and min(depth, ir) < 10:
        frames = pipe.wait_for_frames(300)
        if frames is None:
            continue
        d, i = frames.get_depth_frame(), frames.get_ir_frame()
        if d is not None and d.get_data_size() >= 1280*800*2:
            depth += 1
        if i is not None and i.get_data_size() >= 1280*800:
            ir += 1
    print(f"Кадры глубины {depth}, ИК {ir}")
    if min(depth, ir) < 10:
        raise SystemExit("Ferret USB — недостаточно кадров")
    print("Ferret USB OK")
finally:
    pipe.stop()
PY
