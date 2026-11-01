# modules/ferret

Захват и обработка облака точек с камеры **Creality CR-Scan Ferret** (Orbbec Gemini 215),
патченной под Windows Orbbec SDK v2 (патч живёт в отдельном репозитории —
`OrbbecSDK_v2_WIN-cr-scan-ferret-win-v2.10.6`, см. `../../CLAUDE.md`).

## Окружение

Требует Python 3.12 (`venv312/`, не системный Python) — создано и запатчено один раз
под `pyorbbecsdk2`, переустанавливать не нужно. Все команды ниже запускать из
`modules/ferret/`:

```powershell
cd D:\rawshan\modules\ferret
.\venv312\Scripts\python.exe <script>.py
```

## Файлы

### Движок захвата
- **`ferret_camera.py`** — тонкая обёртка над `pyorbbecsdk`: синхронизированные
  depth+color+IR кадры, IMU (через Madgwick fusion), intrinsics. Все остальные
  скрипты строятся поверх `FerretCamera`. Известные фиксы внутри: mirror depth/IR
  (не color), без `AlignFilter` (Ferret не отдаёt полную модель дисторсии — см.
  docstring `read()`), опциональный `depth_precision` (см. ниже).

### Одиночный снимок (max quality)
- **`single_shot_max_quality.py`** — CLI: усредняет N depth-кадров (камера
  статична) → IR-guided edge-aware denoise → IR-confidence маска → back-projection
  в point cloud, опционально с цветом. `python single_shot_max_quality.py --help`
  за полным списком флагов.
- **`capture_ui.py`** — живой превью (color/depth/IR) + кнопка снимка (`SPACE`/`c`
  обычный, `u` — ultra, больше кадров усреднения) + три режима просмотра результата
  (`1` ЧБ / `2` цвет / `3` карта высот).

### Тесты точности
- **`precision_test.py`** — воспроизводит precision/accuracy методологию статьи
  SL Sensor (ETH Zurich, *Automation in Construction* 2022): N повторных статичных
  сканов → depth std dev по пикселю (precision) + RANSAC-плоскость → ESD (accuracy
  proxy). См. **`PRECISION_FINDINGS.md`** за результатами и выводами.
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
cd D:\rawshan\modules\ferret

# Живой просмотр + снимок
.\venv312\Scripts\python.exe capture_ui.py

# Одиночный снимок, максимальное качество, сохранить в файл
.\venv312\Scripts\python.exe single_shot_max_quality.py --save scan.ply

# Тест точности (направить камеру на чистую плоскую поверхность, не двигать)
.\venv312\Scripts\python.exe precision_test.py --roi 0.3
```
