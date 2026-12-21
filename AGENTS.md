# Rawshan · инструкции Codex

Начинай с этого файла и `git status -sb`. До чтения кода открой в Obsidian
`~/Desktop/Rawshan/00 Главная.md`, `Проект/Карта кода.md` и одну заметку по задаче.
Для архитектуры используй «Архитектура ПО». Сверь рабочую ветку и открой на GitHub
[указатель документации](docs/README.md) и нужный раздел ближайшего README.md
именно этой ветки. Если хранилище или GitHub недоступны, воспользуйся локальными
Markdown-файлами рабочей копии. Затем читай только нужную функцию и её тесты.

В ответе ссылайся на нужный раздел. Если код изменился, сверь конкретный факт
и поправь инструкцию. Историю ищи по теме в PROJECT_LOG.md. Не перечитывай проект,
журнал, SDK или исследования целиком для восстановления контекста.
При добавлении подсистемы обнови указатель и её README.

| Задача | С чего начать | Где править |
|---|---|---|
| Запуск на ПК и порядок проверки | [Ярлыки и циклы](docs/pc_start.md) · [Приёмка S18.9](docs/milling_s185.md) | `apps/launch.py`, `apps/launch.cmd`, `apps/launch.sh`, `tests/test_launch.py` |
| Что готово, что проверить дальше | [Состояние и результаты](docs/status.md) | [Журнал решений](PROJECT_LOG.md), искать по теме |
| Архитектура, данные, новый процесс | [Дерево и правила слоёв](docs/architecture.md) | `rawshan/core/paths.py`, `rawshan/processes/registry.py` |
| Панель станции, API | [Веб-панель](apps/web/README.md) | `apps/web/`, `rawshan/station/service.py` |
| Покраска, карта слоя, движение | [Модель](rawshan/processes/paint/README.md) · [Интерфейс](docs/simulation.md#покраска-3d) | `apps/web/paint/`, `experiments/paint/`, `rawshan/processes/paint/` |
| Скан детали, стол, качество сетки | [Скан объекта](docs/object_scan.md) | `rawshan/scan/object/` |
| Объединение подготовки и лаборатории, полный цикл А4 | [Прогоны, ограничения и команды](docs/milling_integration.md) | `experiments/milling/{scan_cycle_sim,servo_cycle_sim}.py`, `tests/test_milling_integration.py` |
| Подготовка фрезеровки, Ferret и проверка Z | [Панель без оборудования и карта кода](docs/milling_prep.md) · [G-code](docs/milling_optimize.md) · [Контур](docs/milling_stock.md) · [Досъёмка](docs/milling_rescan.md) | `apps/mill/static/prep.js`, `apps/mill/stock_capture.py`, `rawshan/processes/milling/{optimize,stock,scan_quality,scan_map}.py` |
| Автокалибровка камеры на столе | Obsidian «Калибровки» → [Автообход ChArUco](docs/ferret_recalibration.md#автообход-на-столе-в-s189) | `apps/mill/calibration.py`, `apps/mill/static/calibration.*`, `rawshan/calib/auto_{board,capture}.py`, `tests/test_mill_auto_calibration.py` |
| Фрезеровка, UCS, G-code | [Оси и подвоз](docs/milling_surface.md#подвоз-к-углам-программы) · [Проверка Z](rawshan/processes/milling/README.md#рабочая-глубина-и-быстрые-ходы) · [Квадрат на модели](examples/milling/README.md) | `apps/mill/` (8100), `rawshan/processes/milling/` |
| ServoEsJ 10 мс, задержки IK и прежние ветки | В Obsidian «ServoEsJ и герб А4» → [Сравнение в панели](docs/milling_servo10.md#сравнение-в-панели) | `apps/mill/service.py`, `machine.py` → `servo_fast_pending`, `experiments/milling/servo10_lab.py`, `tests/test_milling_servo_fast.py`, `tests/mill_servo_controls.cjs` |
| Журналы, подбор ServoEsJ, адаптивные касания, сравнение А4 | [Результаты и команды](docs/milling_lab.md) | `rawshan/processes/milling/{telemetry,tuning,scan_map}.py`, `rawshan/station/journal.py`, `experiments/milling/trace_report.py`, `tests/test_milling_lab.py` |
| ServoEsJ, тряска, скан и пять касаний | [Цикл в модели](rawshan/processes/milling/README.md#герб-а4-со-сканом-и-пятью-касаниями) · [Скан камерой](docs/milling_surface.md#скан-камерой) | `rawshan/processes/milling/{servo,scan_map,guided,machine}.py`, `experiments/milling/{servo_cycle_sim,scan_cycle_sim}.py`, `tests/test_milling_{cycle,scan,servo}.py` |
| Анализ 3D, пики, зазоры, оптимизация времени | [Методика А4](docs/milling_lab.md#анализ-траектории-и-зазоров) | `rawshan/processes/milling/trajectory_review.py`, `apps/mill/static/material-{review,clearance}.js`, `tests/test_milling_review.py`, `tests/milling_material.cjs` |
| Симулятор 3D, Кино, снятие материала, робот и карта Z | [Модель заготовки](rawshan/processes/milling/README.md#снятие-материала-в-3d) | `apps/mill/static/material*`, `rawshan/processes/milling/{material,programs}.py`, `experiments/milling/material_preview.py`, `tests/test_milling_material.py`, `tests/milling_material.cjs` |
| Штукатурка и стена | [Симулятор](docs/simulation.md#штукатурка) · [Смесь и вся стена](rawshan/processes/plaster/README.md#свежая-смесь) · [Скан](rawshan/scan/README.md) | `apps/web/plaster/`, `experiments/sim/plaster_{cycle,motion,preview,physics,whole}.py`, `tests/test_plaster_*.py`, `rawshan/processes/plaster/`, `rawshan/scan/` |
| Оборудование | [Рука](rawshan/hw/arm/README.md) · [Камера](rawshan/hw/camera/README.md) · [Привязка](docs/handeye.md) · [QuickLink](docs/quicklink.md) | `rawshan/hw/`, `rawshan/calib/`, [движение](rawshan/motion/README.md) |
| Проверки | [Тесты по задаче](tests/README.md) · [Запуск Mac](docs/mac.md) · [Выезд](docs/robot_test_checklist.md) | `tests/`, `rawshan/station/sim/` |

- Общайся по-русски. Рабочая ветка проекта на GitHub — `claude/rawshan-dev`.
  Для совместной проверки подготовки и лаборатории фрезеровки — `codex/mill-integration`. База `mill-camera-scan` вошла в `claude/rawshan-dev` на `86ca58d2`.
  Проверяй фактические ветку и адрес перед отправкой. В `master` без прямой просьбы не сливай.
- По умолчанию работай в симуляторе. На Mac для покраски есть `./Paint-sim.command`.
  На экране покраски есть переход к симуляции слоя штукатурки. Для скана стены используй `python apps/web/server.py --sim wall` в окружении проекта.
  Для панели фрезеровщика без оборудования — `python apps/mill/server.py --offline --port 8110`. Штатная панель без `--offline` и общая станция без `--sim` работают с оборудованием. Для испытаний на роботе нужно явное поручение.
- Python 3.12. Windows использует включённую в Git `.venv` с патчами Ferret, Mac использует
  локальную `.venv-mac`. Не перезаписывай калибровки и сканы. В связанном worktree
  поставь путь текущего репозитория первым в `PYTHONPATH`.
- Процессы независимы. Общая логика идёт в нижележащие слои. Проверка — `test_layers`.
- После изменений обновляй профильный Markdown и при изменении статуса [сводку](docs/status.md).
  Решения с причинами добавляй в конец `PROJECT_LOG.md`. Исторические замеры сохраняй.
- Если доступно локальное хранилище Obsidian `~/Desktop/Rawshan`, сверяй
  «00 Главная» и «Карта кода» с текущей веткой. После изменений обновляй профильные
  заметки и ссылки. Разделяй результаты симуляции, планы и испытания на оборудовании.
