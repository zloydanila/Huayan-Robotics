#!/bin/bash
set -eu
cd "$(dirname "$0")/.."
python=.venv-mac/bin/python
if [[ ! -x "$python" ]]; then
    common=$(git rev-parse --git-common-dir 2>/dev/null || true)
    if [[ -n "$common" ]]; then python="$common/../.venv-mac/bin/python"; fi
fi
if [[ ! -x "$python" ]]; then
    echo 'Не найдено окружение .venv-mac. Инструкция по установке в docs/mac.md.'
    exit 1
fi
exec "$python" -m apps.launch "$@"
