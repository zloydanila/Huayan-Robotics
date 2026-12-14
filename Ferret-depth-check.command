#!/bin/bash
set -eu
cd "$(dirname "$0")"
python="$PWD/.venv-mac/bin/python"
if [[ ! -x "$python" ]]; then
    common=$(git rev-parse --path-format=absolute --git-common-dir)
    python="$common/../.venv-mac/bin/python"
fi
[[ -x "$python" ]] || { echo "Не найдено окружение .venv-mac"; exit 1; }
link() {
    /usr/sbin/ioreg -r -p IOUSB -n 'CR-Scan Ferret' -l -w0 |
        /usr/bin/awk '/"UsbLinkSpeed" =/{print $3;exit}'
}
mode=${1:---depth}
case "$mode" in
    --profiles-only|--ir-only|--depth) ;;
    *) echo "Параметры: --profiles-only, --ir-only или --depth"; exit 2 ;;
esac
if /usr/bin/pgrep -x CrealityScan >/dev/null; then
    echo "Сохраните проект и завершите Creality Scan через ⌘Q. Тест не запущен."
    exit 1
fi
speed=$(link)
[[ -n "$speed" ]] || { echo "macOS не видит Ferret на USB. Переподключите камеру."; exit 1; }
echo "Ferret USB — $speed бит/с"
if [[ "$mode" == --profiles-only ]]; then
    echo "Проверка доступа к профилям глубины без запуска съёмки."
else
    [[ "$speed" -ge 5000000000 ]] || { echo "Для проверки потока нужен USB 3."; exit 1; }
    if [[ "$mode" == --ir-only ]]; then
        echo "Один ИК-поток Y8 без глубины, робота и записи кадров."
    else
        echo "Один поток глубины, без робота и записи кадров."
    fi
fi
echo "Закройте приложения съёмки."
echo "Запускается только тест через sudo. Пароль Mac вводите в Терминале. Отмена Ctrl+C."
cd /
report_link() {
    local after
    after=$(link)
    echo "USB после теста — ${after:-камера отсутствует}"
}
trap report_link EXIT
/usr/bin/sudo -k -H -- "$python" -I -B -u - "$mode" <<'PY'
import os
import sys
import tempfile
import time
with tempfile.TemporaryDirectory(prefix="ferret-", dir="/private/tmp") as tmp:
    os.chdir(tmp)
    import pyorbbecsdk as ob
    ob.Context.set_logger_to_file(ob.OBLogLevel.NONE, tmp)
    ctx = ob.Context()
    devices = ctx.query_devices()
    if devices.get_count() != 1:
        raise SystemExit("Для теста нужна одна Ferret.")
    dev = devices.get_device_by_index(0)
    info = dev.get_device_info()
    if (info.get_vid(), info.get_pid()) != (0x2bc5, 0x069c):
        raise SystemExit("Это не Ferret 2bc5:069c.")
    mode = sys.argv[1]
    ir = mode == "--ir-only"
    work_mode = dev.get_current_depth_mode_name() or ""
    print("Текущий режим Ferret:", work_mode or "не указан")
    if mode == "--depth" and "calibrat" in work_mode.lower():
        raise SystemExit("В режиме калибровки канал глубины может быть занят правой ИК-камерой. Y16 не запущен.")
    pipe = ob.Pipeline(dev)
    sensor = ob.OBSensorType.IR_SENSOR if ir else ob.OBSensorType.DEPTH_SENSOR
    fmt = ob.OBFormat.Y8 if ir else ob.OBFormat.Y16
    profiles = pipe.get_stream_profile_list(sensor)
    modes = []
    for i in range(profiles.get_count()):
        p = profiles.get_stream_profile_by_index(i).as_video_stream_profile()
        w,h,f = p.get_width(), p.get_height(), p.get_fps()
        if p.get_format() == fmt and min(w,h,f)>0:
            modes.append((w*h*f,w,h,f,i))
    if not modes:
        raise SystemExit(f"Нет доступного профиля {fmt}")
    options = ", ".join(f"{w}×{h}@{f}" for _,w,h,f,_ in sorted(modes))
    if mode == "--profiles-only":
        print("Ferret PROFILES OK. Режимы Y16:", options)
        sys.exit(0)
    if ir:
        modes = [m for m in modes if m[1:4] == (1280,800,20)]
        if not modes:
            raise SystemExit("Нет Y8 1280×800@20. Профили ИК: " + options)
    _,w,h,f,i = min(modes)
    label = "ИК Y8" if ir else "Глубина Y16"
    print(f"{label} — {w} × {h}, {f} кадр/с")
    cfg = ob.Config()
    cfg.enable_stream(profiles.get_stream_profile_by_index(i))
    pipe.start(cfg)
    try:
        until = time.monotonic() + 10
        count = nonempty = 0
        while time.monotonic() < until:
            frames = pipe.wait_for_frames(500)
            if frames is None:
                continue
            d = frames.get_ir_frame() if ir else frames.get_depth_frame()
            if d is not None and d.get_data_size() >= w*h*(1 if ir else 2):
                count += 1
                if any(memoryview(d.get_data()).cast('B')[::257]):
                    nonempty += 1
        print(f"Кадров за 10 секунд: {count}, с ненулевыми отсчётами в выборке: {nonempty}")
        if count < 10 or not nonempty or (ir and nonempty < 100):
            raise SystemExit("Нет устойчивого потока " + label)
    finally:
        pipe.stop()
    print("Ferret IR OK" if ir else "Ferret DEPTH OK")
PY
