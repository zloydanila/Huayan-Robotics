#!/bin/bash
set -eu
cd "$(dirname "$0")"
python="$PWD/.venv-mac/bin/python"
if [[ ! -x "$python" ]]; then
    common=$(git rev-parse --path-format=absolute --git-common-dir)
    python="$common/../.venv-mac/bin/python"
fi
echo "Ferret для фрезеровщика. Пароль Mac вводите здесь для доступа к USB."
echo "Права администратора получит только процесс камеры. Для остановки Ctrl+C."
exec "$python" -IBu setup/mac/ferret_service.py
