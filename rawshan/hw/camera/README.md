# rawshan/hw/camera

[Установка на Mac](../../../docs/mac.md) · [Привязка камеры](../../../docs/handeye.md) ·
[Статическая точность Ferret](../../../experiments/ferret/precision/PRECISION_FINDINGS.md).
Обработка кадров для [карты Z](../../../docs/milling_surface.md) находится в
`rawshan/processes/milling/surface_camera.py`, для [деталей](../../../docs/object_scan.md) в `rawshan/scan/object/`.

[Мастер ChArUco](../../../docs/ferret_recalibration.md#автообход-на-столе-в-s189) открывает цвет и глубину с `require_single=True`. При нескольких устройствах SDK выбор первой камеры запрещён. Режим съёмки карты Z остаётся прежним.

Захват и обработка облака точек с камеры **Creality CR-Scan Ferret** (Orbbec Gemini 215),
патченной под Windows Orbbec SDK v2. Исходники SDK/патча — `../../../vendor/orbbec-sdk/`
(полный форкнутый репозиторий, для справки — как именно работает PID-патч/vendor XU
команды активации проектора/бинарный патч `ob_frame_processor.dll`).

## Структура модуля

```
rawshan/hw/camera/
├── ferret_camera.py      ← МОДУЛЬ: импортируемый движок захвата (FerretCamera)
├── README.md               (этот файл)
└── tests/                  — испытательные проги, НЕ часть публичного API модуля
    ├── README.md            — подробное описание каждого файла/подпапки
    ├── precision/           — тесты точности/повторяемости (precision_test.py,
    │                          PRECISION_FINDINGS.md)
    ├── single_shot/         — одиночный снимок и просмотр (single_shot_max_quality.py,
    │                          capture_ui.py, plane_deviation.py)
    └── live_scanner/        — многокадровый ICP/TSDF сканер, НЕ RTAB-Map
                               (scan_engine.py, scanner_app.py) — TODO: вынести в
                               подключаемый модуль, когда доработка закончится
```

`ferret_camera.py` — единственный файл, который в будущем будет импортировать
основная программа робота (`robot/`). Подробности по каждому тестовому скрипту —
`tests/README.md`.

## Окружение

Один общий venv на весь репозиторий — `../../.venv/` (не per-module). Создан и
запатчен под `pyorbbecsdk2` (патч `OrbbecSDK.dll`/`ob_frame_processor.dll` в
site-packages именно этого venv — см. `vendor/orbbec-sdk/` за процедурой патча,
если venv придётся пересоздать). Включён в git (не в `.gitignore`) по решению
проекта — не стандартная практика для venv, но гарантирует, что патч DLL не
придётся повторять на каждой машине.

## Снимок для фрезеровщика

`FerretCamera(surface_only=True)` запускает Y16 и Y8 без MJPG и IMU. Подбирается общая частота
для 1280 × 800 в порядке 20, 30, 15, 10, 5 кадров/с. В этом режиме `read()` возвращает
`DepthIRFrame` с возможными пропусками одного потока. Наборы накапливаются раздельно
только при неподвижной камере. Для обычного RGB-D сканирования сохраняется `RGBDFrame`.
После прогрева 3 с фрезеровщик ждёт до 10 с по 24 кадра каждого потока. Для пикселя глубины
нужно минимум 18 измерений в интервале (100, 700) мм с дисперсией до 1 мм².
[Проверка на Windows](../../../docs/milling_surface.md#если-нет-снимка-ferret).

## Ключевая находка: precision level

У Ferret есть `OB_PROP_DEPTH_PRECISION_LEVEL_INT`, дефолт прошивки — 1мм квантование.
Это само по себе создавало ~0.3-0.5мм видимого "шума" в precision-тестах — не реальный
шум сенсора, а артефакт округления. Включение `ZERO_POINT_ZERO_FIVE_MM` (0.05мм)
снизило mean std dev на порядок (с 0.297мм до 0.013-0.015мм) — подробности и полная
таблица результатов в `tests/precision/PRECISION_FINDINGS.md`.

`single_shot_max_quality.py`, `capture_ui.py`, `precision_test.py` используют этот
точный precision level явно. `ferret_camera.py`'s `FerretCamera()` по умолчанию
(`depth_precision=None`) НЕ трогает прошивку — чтобы `scan_engine.py`/`scanner_app.py`
(которые ожидают `uint16`/1мм для PNG-персистенции кадров) не сломались. `depth_mm`
становится `float32` только когда precision реально запрошена выше дефолтной.

## Справочно: отчёт по точности (PDF)

`tests/precision/Ferret_Precision_Report.pdf` — методика + результаты + графики
precision/accuracy тестов на трёх дистанциях (200/260/300мм), собран скриптом
`tests/precision/generate_report.py` из сырых данных в `tests/precision/raw_data/`.

Коротко: **рекомендуемая рабочая дистанция — 260мм** (лучший баланс precision/ESD
среди протестированных точек). На этой дистанции mean std dev 0.011-0.016мм, ESD
(accuracy proxy через RANSAC-плоскость) 0.12-0.22мм в зависимости от ROI — что на
полтора-два порядка точнее типичных допусков строительных отделочных работ, то есть
Ferret с описанным пайплайном обработки (0.05мм precision level + IR-guided denoise +
фильтрация глитч-кадров) достаточен для задачи определения отклонения стены от
плоскости без необходимости в дополнительном активном structured-light оборудовании.
Также задокументирован рабочий диапазон дистанций в условиях теста (~170-330мм, уже
официального паспортного 150-700мм Creality) и эффект транзиентных сбоев отдельных
кадров (решается фильтрацией перед усреднением серии — см. `_reject_glitched_frames()`
в `single_shot_max_quality.py`).

## Быстрый старт

```powershell
# Живой просмотр + снимок
cd experiments/ferret/single_shot
../../../../.venv/Scripts/python.exe capture_ui.py

# Тест точности (направить камеру на чистую плоскую поверхность, не двигать)
cd experiments/ferret/precision
../../../../.venv/Scripts/python.exe precision_test.py --roi 0.3
```

Подробности по всем флагам и файлам — `tests/README.md`.
