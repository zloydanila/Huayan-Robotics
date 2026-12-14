#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
base=$PWD
python="$base/.venv-mac/bin/python"
if [[ ! -x "$python" ]]; then
    common=$(git rev-parse --path-format=absolute --git-common-dir)
    python="$common/../.venv-mac/bin/python"
fi
[[ -x "$python" ]] || { echo "Не найдено окружение .venv-mac"; exit 1; }
sdk="$base/build/ferret-stereo"
stage="$base/build/ferret-stereo-python"
pkg="$stage/pyorbbecsdk"
if [[ "${1:-}" == --build ]]; then
    # Compile as the normal user. Never replace the SDK in the project environment.
    mkdir -p "$pkg"
    cmake -S vendor/orbbec-sdk -B "$sdk" -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_OSX_ARCHITECTURES="$(uname -m)" -DCMAKE_CXX_FLAGS=-DRAWSHAN_FERRET_STEREO_PROBE \
        -DOB_BUILD_EXAMPLES=OFF -DOB_BUILD_TOOLS=OFF -DOB_BUILD_TESTS=OFF -DOB_BUILD_DOCS=OFF
    cmake --build "$sdk" -j 5
    lib=$(find "$sdk" -name 'libOrbbecSDK.*dylib' -type f -print -quit)
    [[ -n "$lib" ]] || { echo "Не найдена сборка SDK"; exit 1; }
    src=$("$python" -I -c 'import sysconfig;print(sysconfig.get_path("platlib"))')/pyorbbecsdk
    cp "$src"/__init__.py "$src"/pyorbbecsdk*.so "$src"/OrbbecSDKConfig.xml "$pkg/"
    cp -R "$src"/config "$src"/extensions "$pkg/"
    cp "$lib" "$pkg/libOrbbecSDK.2.dylib"
    codesign --force --sign - "$pkg/libOrbbecSDK.2.dylib"
    "$python" -IB "$base/setup/mac/ferret_stereo.py" --verify
    exit 0
fi
mode=--capture
if [[ $# == 1 && "$1" == --plane ]]; then
    mode=--plane
    echo "Проверка плоскости. Держите камеру и плоскую мишень с рисунком неподвижно."
elif [[ $# != 0 ]]; then
    echo "Без параметров — тест ИК. --plane — плоскость. --build — сборка."
    exit 2
fi
[[ -f "$pkg/libOrbbecSDK.2.dylib" ]] || { echo "Сначала выполните ./Ferret-stereo-check.command --build"; exit 1; }
if /usr/bin/pgrep -x CrealityScan >/dev/null; then
    echo "Сохраните проект и завершите Creality Scan через ⌘Q."
    exit 1
fi
link_speed() {
    /usr/sbin/ioreg -r -p IOUSB -n 'CR-Scan Ferret' -l -w0 |
        /usr/bin/awk '/"UsbLinkSpeed" =/{print $3}'
}
[[ "$(link_speed)" == 5000000000 ]] || { echo "Нужна одна Ferret на 5 Гбит/с"; exit 1; }
echo "Только две ИК-камеры Ferret, 10 секунд. Без робота, сохранения кадров и смены режима."
echo "Пароль Mac введите в Терминале для одного теста через sudo. Отмена Ctrl+C."
cd /
trap 'echo "USB после теста — $(link_speed) бит/с (пусто, если камера отсутствует)"' EXIT
/usr/bin/sudo -k -H -- "$python" -I -B -u "$base/setup/mac/ferret_stereo.py" "$mode"
