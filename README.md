<div align="center">

# Rawshan

**ПО робота-штукатура: 3D-скан стены коботом, карта неровностей и план штукатурки**

Камера Creality CR-Scan Ferret (Orbbec Gemini 215) на руке Huayan Elfin E12 сканирует
участок стены, сшивает кадры в одно облако точек и считает, сколько штукатурки нужно
и где, чтобы стена стала ровной. Управление идёт через браузер, поверх штатного пульта Huayan.

![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)
![Open3D](https://img.shields.io/badge/Open3D-point%20clouds-1F6FEB)
![FastAPI](https://img.shields.io/badge/FastAPI-web%20panel-009688?logo=fastapi&logoColor=white)
![Robot](https://img.shields.io/badge/robot-Elfin%20E12-3790fc)
![Camera](https://img.shields.io/badge/camera-Orbbec%20Gemini%20215-555)
![Platform](https://img.shields.io/badge/platform-Windows-0078D6?logo=windows&logoColor=white)
![Status](https://img.shields.io/badge/status-R%26D-orange)

</div>

<p align="center">
  <img src="docs/img/heightmap.png" width="48%" alt="Карта высот стены">
  <img src="docs/img/fill_plan.png" width="48%" alt="План штукатурки">
</p>
<p align="center"><sub>Реальный скан участка 28×17 см: слева отклонение от плоскости (красное — бугры, синее — ямы), справа нужная толщина слоя штукатурки.</sub></p>

---

## Что уже работает

| | |
|---|---|
| **Скан по двум углам** | Джогом наводишь камеру на два противоположных угла, робот сам строит сетку кадров (перекрытие 50 или 65 %) и объезжает её змейкой. 3×3 кадра — около 45 с. |
| **Удержание дистанции** | Камера держит 26 см до стены (лучшая точность сенсора), кадр снимается только после остановки руки. |
| **Сшивка** | Pose graph + адаптивный GICP. Положение вдоль стены берётся из поз робота, по глубине уточняется по перекрытиям. Самокалибровка постоянной «волны» глубины камеры и выравнивание кадров убирают швы. |
| **Повторяемость** | Два скана одной стены совпадают до **0,33 мм** (std), 90 % точек — в пределах ±0,5 мм. |
| **Карта высот** | Отклонения от средней плоскости в мм, сетка 2 мм. |
| **План штукатурки** | Целевая плоскость, толщина слоя в каждой точке, объём в литрах и килограммах, выступы, которые надо срезать. |
| **Отвес** | Завал стены от вертикали в мм/м — по позам руки, без жёсткой калибровки камеры. |
| **Веб-панель** | Страница Rawshan внутри пульта Huayan: камера, джог (держишь — едет, с защитой от наезда на стену), автокалибровка осей, шаги «калибровка → область → скан», вкладка результатов. |

<p align="center">
  <img src="docs/img/ui_scan.png" width="49%" alt="Вкладка «Сканирование»">
  <img src="docs/img/ui_results.png" width="49%" alt="Вкладка «Результаты»">
</p>
<p align="center"><sub>Веб-панель: вкладки «Сканирование» и «Результаты» (на скриншоте — макет без видео с камеры).</sub></p>

## Железо

| | |
|---|---|
| Рука | **Huayan Robotics Elfin E12**, контроллер в сети `192.168.157.x`, SDK `HRIF_*` (`vendor/elfin-sdk`) |
| Камера | **Creality CR-Scan Ferret** = Orbbec Gemini 215, структурированный свет, 1280×800 Y16. Нужен **USB 3** |
| Крепление | Сейчас — шаровая головка на фланце (временно). Жёсткий кронштейн и hand-eye калибровка — в планах |
| ПК | Windows-ноутбук, кабель Ethernet к контроллеру (статический IP `192.168.157.3/24`) |

## Быстрый старт

```powershell
git clone git@github.com:zloydanila/Huayan-Robotics.git rawshan
cd rawshan
git lfs pull                                   # Open3D.dll хранится в Git LFS

.\.venv\Scripts\python.exe robot\web\server.py # сервер панели
```

Или просто двойной клик по **`Rawshan.cmd`** (на рабочем ноутбуке — ярлык «Rawshan» на рабочем столе):
сервер запустится, и страница откроется сама.

Открыть в браузере **http://localhost:8000/ui/** — это пульт Huayan с вкладкой **Rawshan**.
Дальше на странице: **Подключить → Автокалибровка → Угол 1 / Угол 2 → Сухой прогон → Скан**.

> `.venv` лежит в репозитории сознательно: внутри пропатченные DLL Orbbec SDK для Ferret
> (см. [CLAUDE.md](CLAUDE.md)). Нужен **Python 3.12 x64** (`python-3.12.10-amd64.exe` с python.org, не ARM64);
> путь к нему `.venv` находит сам: `Rawshan.cmd` при первом запуске вызывает `setup_venv.ps1`.
> Вручную: `powershell -ExecutionPolicy Bypass -File setup_venv.ps1` (или `-PythonHome <папка>`).
> `.venv\pyvenv.cfg` у каждого компьютера свой и в git не хранится.
> Без робота: `server.py --no-robot` — только пульт через `/ui`.

## Как это устроено

```mermaid
flowchart LR
    B["Браузер<br/>пульт Huayan + страница Rawshan"] -- "/ui, /rawshan/api" --> S["robot/web/server.py<br/>FastAPI + прокси пульта"]
    S --> R["robot/service.py<br/>поток ~30 Гц: камера + рука"]
    R --> C["modules/ferret<br/>камера Ferret"]
    R --> E["modules/elfin<br/>рука Elfin E12"]
    R --> W["modules/wall_scan_test<br/>план → скан → сшивка → карта"]
    R --> SS["modules/standoff_safety<br/>дистанция, препятствия"]
    S -. "TCP 7001 / 9999 / 9977" .-> K["Контроллер Elfin<br/>192.168.157.2"]
    E --> K
```

Скан по шагам:

1. **План** (`scan_region.py`) — по двум углам и перекрытию строится сетка точек.
2. **Съёмка** (`wall_scan_checkpoint1.py`) — подъезд на 26 см, остановка, усреднение 15 кадров; обработка кадра идёт в фоновом процессе, пока рука едет к следующей точке.
3. **Обработка кадра** — вычитание волны камеры (`depth_pattern.py`), шумоподавление по IR, облако точек.
4. **Сшивка** (`pose_graph_stitch.py`) — пары соседних кадров + замыкания между рядами, оптимизация графа; затем `seam_adjust.py` выравнивает кадры по перекрытиям.
5. **Результат** — карта высот (`wall_heightmap.py`), план штукатурки (`fill_plan.py`), отвес (`plumb.py`).

## Структура

```
├── robot/                  общее ПО робота: сервис и веб-панель
│   ├── service.py          владелец камеры и руки, команды из браузера, безопасность
│   └── web/                server.py (FastAPI) + static/panel.js (страница Rawshan)
├── modules/
│   ├── ferret/             камера: захват, обработка, тесты точности
│   ├── elfin/              рука: подключение, позы, SpeedL/MoveL, стоп
│   ├── standoff_safety/    дистанция до стены, препятствия, регулятор удержания
│   └── wall_scan_test/     скан стены: план, съёмка, сшивка, карты, план штукатурки
│       └── tests/          запуск без веба, офлайн-пересшивка, сравнение сканов, калибровка камеры
├── vendor/                 SDK: Orbbec (патч под Ferret), Elfin CPS
├── research/               обзоры рынка, подходы к регистрации, статьи
├── PROJECT_LOG.md          журнал решений и замеров — почему сделано так
└── CLAUDE.md               контекст проекта для разработки
```

Подробности — в README модулей: [robot](robot/README.md) · [ferret](modules/ferret/README.md) ·
[elfin](modules/elfin/README.md) · [standoff_safety](modules/standoff_safety/README.md) ·
[wall_scan_test](modules/wall_scan_test/README.md).

## Полезные инструменты

```powershell
# пересшить сохранённый скан без робота
.\.venv\Scripts\python.exe modules\wall_scan_test\tests\offline_restitch_grid.py modules\wall_scan_test\tests\debug_runs\<скан>
# сравнить два скана одной области (повторяемость)
.\.venv\Scripts\python.exe modules\wall_scan_test\tests\compare_scans.py debug_runs\<A> debug_runs\<B>
# перекалибровать волну глубины камеры по готовым сканам (новая камера / другая дистанция)
.\.venv\Scripts\python.exe modules\wall_scan_test\tests\calibrate_depth_pattern.py
```

## Дорожная карта

- [x] Камера Ferret под Windows, тесты точности (рабочая дистанция 260 мм)
- [x] Управление рукой Elfin, удержание дистанции до стены
- [x] Скан участка по двум углам, сшивка, карта высот
- [x] Веб-панель поверх пульта Huayan
- [x] План штукатурки, отвес, подавление швов
- [ ] Проверка абсолютной точности по эталонной плоскости
- [ ] Жёсткое крепление камеры + hand-eye калибровка
- [ ] Скан больших стен: склейка нескольких участков с разных положений робота
- [ ] Инструмент и траектории нанесения по плану штукатурки

---

<sub>Проект в стадии исследований и разработки. Журнал решений, замеров и отброшенных вариантов — в [PROJECT_LOG.md](PROJECT_LOG.md).</sub>
