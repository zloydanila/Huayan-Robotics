#!/bin/bash
# Double-click on macOS. A simulation-only station bound to loopback.
set -eu
cd "$(dirname "$0")"
url=http://127.0.0.1:8130/rawshan/paint/
ready() {
    curl -fsS --max-time 2 "$url" 2>/dev/null | grep -q 'Покраска 3D · Rawshan'
}
if ready; then
    open "$url"
    exit 0
fi
python=.venv-mac/bin/python
if [[ ! -x "$python" ]]; then
    # Linked worktrees can use the environment of the primary checkout.
    common=$(git rev-parse --git-common-dir 2>/dev/null || true)
    if [[ -n "$common" ]]; then python="$common/../.venv-mac/bin/python"; fi
fi
if [[ ! -x "$python" ]]; then
    echo 'Не найдено окружение .venv-mac. Инструкция по установке в docs/mac.md.'
    exit 1
fi
echo "Симулятор покраски · $url"
echo 'Оставьте это окно открытым. Для остановки нажмите Ctrl+C.'
if [[ "${1:-}" != "--no-browser" ]]; then
    (for i in {1..60}; do
        if ready; then open "$url"; break; fi
        sleep 0.5
    done) &
fi
export RAWSHAN_SIM=hood
exec "$python" -c 'from apps.web.server import create_app
import uvicorn
uvicorn.run(create_app("localhost", sim="hood"), host="127.0.0.1", port=8130, log_level="warning")'
