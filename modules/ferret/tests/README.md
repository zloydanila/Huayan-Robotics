# modules/ferret/tests — испытательные проги

Все скрипты здесь используют `ferret_camera.py` (модуль, `../ferret_camera.py`) как
движок захвата, но сами по себе — самостоятельные запускаемые проги, не часть
публичного API модуля. Общий `.venv` репозитория — `../../../.venv/` (4 уровня вверх
от скрипта в подпапке).

## precision/ — тестирование точности и повторяемости

- **`precision_test.py`** — воспроизводит precision/accuracy методологию статьи
  SL Sensor (ETH Zurich, *Automation in Construction* 2022, Table 2/3): N повторных
  статичных сканов → depth std dev по пикселю (precision/повторяемость) + RANSAC-
  фит плоскости → ESD отклонений (accuracy proxy, self-consistency без внешнего
  эталона). Параметры: `--scans`, `--frames`, `--roi` (обрезка кадра по центру,
  исключает края/посторонние объекты), `--plane-threshold`.
- **`PRECISION_FINDINGS.md`** — результаты прогонов `precision_test.py` на разных
  ROI (0.1 / 0.3 / 0.5 / 0.7 / 1.0), сравнение с цифрами из статьи SL Sensor и
  коммерческих RGB-D камер (Azure Kinect, RealSense L515), разбор ключевой находки
  про `OB_PROP_DEPTH_PRECISION_LEVEL_INT` (1мм квантование по умолчанию маскирует
  реальную точность сенсора).

Запуск:
```powershell
cd modules/ferret/tests/precision
../../../../.venv/Scripts/python.exe precision_test.py --roi 0.3
```

## single_shot/ — одиночный снимок и его просмотр

- **`single_shot_max_quality.py`** — CLI: усредняет N depth-кадров (камера статична)
  → IR-guided edge-aware denoise (joint bilateral filter, IR как range-сигнал) →
  IR-confidence маска (отбрасывает пиксели со слабым/засвеченным IR) → back-
  projection в point cloud, опционально с цветом. `--help` за полным списком флагов
  (`--save`, `--voxel`, `--no-color`, `--no-ir-guide`, `--no-ir-confidence`, ...).
  Экспортирует переиспользуемые функции (`average_depth_frames`, `denoise_depth_ir_guided`,
  `ir_confidence_mask`, `depth_to_points`, `process_capture`), которые используют и
  `capture_ui.py`, и `precision/precision_test.py`.
- **`capture_ui.py`** — живой превью (color/depth/IR в одном окне) + кнопка снимка
  (`SPACE`/`c` обычный — 30 кадров, `u` — ultra, 150 кадров) + три режима просмотра
  результата в отдельном Open3D-окне (`1` ЧБ точки / `2` цвет / `3` карта высот,
  цвет по Z через `cv2.COLORMAP_TURBO`).
- **`plane_deviation.py`** — отдельная утилита: читает сохранённый `.ply`, фитит
  RANSAC-плоскость, считает и визуализирует (heatmap) отклонение поверхности от
  неё. Для анализа уже готового скана стены (не для precision-теста — там своя
  копия той же логики на лету, без промежуточного файла).

Запуск:
```powershell
cd modules/ferret/tests/single_shot
../../../../.venv/Scripts/python.exe capture_ui.py
../../../../.venv/Scripts/python.exe single_shot_max_quality.py --save scan.ply
../../../../.venv/Scripts/python.exe plane_deviation.py scan.ply
```

## live_scanner/ — многокадровый ICP/TSDF сканер (НЕ RTAB-Map)

- **`scan_engine.py`** — самописный Open3D-движок: point-to-plane ICP трекинг между
  кадрами (не RGBD-одометрия — профилирование показало 20x разницу в скорости),
  TSDF fusion (`UniformTSDFVolume`, не `ScalableTSDFVolume` — последний сломан в
  используемой версии Open3D), keyframe pose-graph с loop closure для коррекции
  дрейфа. Каждый принятый кадр сохраняется на диск (16-bit PNG depth) для повторной
  сборки после оптимизации графа.
- **`scanner_app.py`** — минимальное приложение поверх `scan_engine.py`: старт/пауза/
  завершение скана с клавиатуры (`s`/`f`/`q`), живой просмотр, сохранение mesh+cloud.

**Статус: испытательный стенд, не стабильный API.** Когда доработка завершится —
по плану (см. `../../../CLAUDE.md`, раздел Roadmap) этот движок станет отдельным
подключаемым модулем (`modules/ferret/scan_engine.py` рядом с `ferret_camera.py`,
или отдельный `modules/scanner/`), а не будет жить в `tests/`.

Запуск:
```powershell
cd modules/ferret/tests/live_scanner
../../../../.venv/Scripts/python.exe scanner_app.py
```

## Примечание про импорты

Каждый скрипт вставляет путь к `modules/ferret/` в `sys.path` вручную (через
`os.path.dirname(...)` от `__file__`, с учётом своей глубины вложенности), чтобы
найти `ferret_camera.py`. `precision_test.py` дополнительно добавляет путь к
`single_shot/`, так как переиспользует функции из `single_shot_max_quality.py` и
`plane_deviation.py`. Если перемещаешь файл в другую подпапку — проверь и поправь
эти `sys.path.insert()` вызовы в начале файла.
