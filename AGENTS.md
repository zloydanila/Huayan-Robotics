# Rawshan · инструкции Codex

Начинай с этого файла и `git status -sb`. Выбери одну строку ниже, открой профильную
документацию и только нужные участки кода и тестов. При ответе ссылайся на нужный
раздел. Если код изменился, сверь конкретный факт и поправь инструкцию. Не перечитывай
проект, журнал, SDK или исследования целиком для восстановления контекста.

Если задача касается отдельного пакета, начни с ближайшего README.md. Если путь неизвестен,
выбери его по [указателю](docs/README.md). Читай нужный раздел и соответствующий тест.
При добавлении подсистемы обнови указатель и её README.

| Задача | С чего начать | Где править |
|---|---|---|
| Запуск на ПК и порядок проверки | [Ярлыки и циклы](docs/pc_start.md) | `apps/launch.py`, `apps/launch.cmd`, `apps/launch.sh`, `tests/test_launch.py` |
| Что готово, что проверить дальше | [Состояние и результаты](docs/status.md) | [Журнал решений](PROJECT_LOG.md), искать по теме |
| Архитектура, данные, новый процесс | [Дерево и правила слоёв](docs/architecture.md) | `rawshan/core/paths.py`, `rawshan/processes/registry.py` |
| Панель станции, API | [Веб-панель](apps/web/README.md) | `apps/web/`, `rawshan/station/service.py` |
| Покраска, карта слоя, движение | [Модель](rawshan/processes/paint/README.md) · [Интерфейс](docs/simulation.md#покраска-3d) | `apps/web/paint/`, `experiments/paint/`, `rawshan/processes/paint/` |
| Скан детали, стол, качество сетки | [Скан объекта](docs/object_scan.md) | `rawshan/scan/object/` |
| Объединение подготовки и лаборатории, полный цикл А4 | [Прогоны, ограничения и команды](docs/milling_integration.md) | `experiments/milling/{scan_cycle_sim,servo_cycle_sim}.py`, `tests/test_milling_integration.py` |
| Подготовка фрезеровки, Ferret и проверка Z | [Панель без оборудования и карта кода](docs/milling_prep.md) · [G-code](docs/milling_optimize.md) · [Контур](docs/milling_stock.md) · [Досъёмка](docs/milling_rescan.md) | `apps/mill/static/prep.js`, `apps/mill/stock_capture.py`, `rawshan/processes/milling/{optimize,stock,scan_quality,scan_map}.py` |
| Фрезеровка, UCS, G-code | [Подход](rawshan/processes/milling/README.md) · [Карта Z](docs/milling_surface.md) | `apps/mill/` (8100), `rawshan/processes/milling/` |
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
