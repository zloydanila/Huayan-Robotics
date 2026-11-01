# modules/ferret

Захват и обработка облака точек с камеры **Creality CR-Scan Ferret** (Orbbec Gemini 215),
патченной под Windows Orbbec SDK v2. Исходники SDK/патча — `../../vendor/orbbec-sdk/`
(полный форкнутый репозиторий, для справки — как именно работает PID-патч/vendor XU
команды активации проектора/бинарный патч `ob_frame_processor.dll`).

## Структура модуля

```
modules/ferret/
├── ferret_camera.py      ← МОДУЛЬ: импортируемый движок захвата (FerretCamera)
├── README.md              (этот файл)
├── PRECISION_FINDINGS.md  — результаты precision/accuracy тестирования
└── tests/                 — испытательные/тестовые проги, НЕ импортируются
    ├── capture_ui.py              извне — каждая запускается как самостоятельный
    ├── single_shot_max_quality.py скрипт (python <script>.py), использует
    ├── precision_test.py          ferret_camera.py через sys.path insert
    ├── plane_deviation.py
    ├── scan_engine.py      ← TODO: когда доработка ICP/TSDF-сканера закончится,
    └── scanner_app.py        вынести его тоже в подключаемый модуль (сейчас
                               это ещё испытательный стенд, не стабильный API)
```

`ferret_camera.py` — единственный файл, который в будущем будет импортировать
основная программа робота (`robot/`). Всё остальное в `tests/` — для ручного
тестирования/калибровки/экспериментов с самой камерой, не часть публичного API модуля.

## Окружение

Один общий venv на весь репозиторий — `../../.venv/` (не per-module). Создан и
запатчен под `pyorbbecsdk2` (патч `OrbbecSDK.dll`/`ob_frame_processor.dll` в
site-packages именно этого venv — см. `vendor/orbbec-sdk/` за процедурой патча,
если venv придётся пересоздать). Включён в git (не в `.gitignore`) по решению
проекта — не стандартная практика для venv, но гарантирует, что патч DLL не
придётся повторять на каждой машине.

```powershell
# из modules/ferret/
..\..\.venv\Scripts\python.exe ferret_camera.py        # сам модуль не имеет __main__

# из modules/ferret/tests/
..\..\..\.venv\Scripts\python.exe capture_ui.py
```

## Файлы в tests/

### Одиночный снимок (max quality)
- **`single_shot_max_quality.py`** — CLI: усредняет N depth-кадров (камера
  статична) → IR-guided edge-aware denoise → IR-confidence маска → back-projection
  в point cloud, опционально с цветом. `--help` за полным списком флагов.
- **`capture_ui.py`** — живой превью (color/depth/IR) + кнопка снимка (`SPACE`/`c`
  обычный, `u` — ultra, больше кадров усреднения) + три режима просмотра результата
  (`1` ЧБ / `2` цвет / `3` карта высот).

### Тесты точности
- **`precision_test.py`** — воспроизводит precision/accuracy методологию статьи
  SL Sensor (ETH Zurich, *Automation in Construction* 2022): N повторных статичных
  сканов → depth std dev по пикселю (precision) + RANSAC-плоскость → ESD (accuracy
  proxy). См. **`../PRECISION_FINDINGS.md`** за результатами и выводами.
- **`plane_deviation.py`** — отдельная утилита: фитит RANSAC-плоскость по
  сохранённому `.ply` и считает отклонение поверхности от неё (для готового скана
  стены, не для precision-теста).

### Live-сканер (ICP/TSDF, НЕ RTAB-Map)
- **`scan_engine.py`** / **`scanner_app.py`** — самописный Open3D-движок:
  point-to-plane ICP трекинг между кадрами, TSDF fusion, pose-graph с loop closure
  на keyframe'ах. Сохраняет каждый принятый кадр на диск (16-bit PNG depth) для
  пересборки после оптимизации графа. Это НЕ интеграция с RTAB-Map — тот путь
  (`rtabmap_bridge`, pybind11-мостик) сознательно не переносился в Rawshan, остаётся
  отдельным экспериментом в `D:\robosoftware`.

## Ключевая находка: precision level

У Ferret есть `OB_PROP_DEPTH_PRECISION_LEVEL_INT`, дефолт прошивки — 1мм квантование.
Это само по себе создавало ~0.3-0.5мм видимого "шума" в precision-тестах — не реальный
шум сенсора, а артефакт округления. Включение `ZERO_POINT_ZERO_FIVE_MM` (0.05мм)
снизило mean std dev на порядок (с 0.297мм до 0.013-0.015мм) — подробности и полная
таблица результатов в **`PRECISION_FINDINGS.md`**.

`single_shot_max_quality.py`, `capture_ui.py`, `precision_test.py` используют этот
точный precision level явно. `ferret_camera.py`'s `FerretCamera()` по умолчанию
(`depth_precision=None`) НЕ трогает прошивку — чтобы `scan_engine.py`/`scanner_app.py`
(которые ожидают `uint16`/1мм для PNG-персистенции кадров) не сломались. `depth_mm`
становится `float32` только когда precision реально запрошена выше дефолтной.

## Быстрый старт

```powershell
cd D:\rawshan\modules\ferret\tests

# Живой просмотр + снимок
..\..\..\.venv\Scripts\python.exe capture_ui.py

# Одиночный снимок, максимальное качество, сохранить в файл
..\..\..\.venv\Scripts\python.exe single_shot_max_quality.py --save scan.ply

# Тест точности (направить камеру на чистую плоскую поверхность, не двигать)
..\..\..\.venv\Scripts\python.exe precision_test.py --roi 0.3
```
