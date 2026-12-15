# Rawshan · устройство проекта

[Карта пакетов](README.md) · [Краткая навигация для Codex](../AGENTS.md). Пути в дереве отсчитываются от корня репозитория.

## Что это за проект

**Rawshan** — робот для отделочных и покрасочных работ на базе 3D-сканирования: камера
Creality CR-Scan Ferret (Orbbec Gemini 215) на фланце промышленной руки **Elfin**, смена
инструмента через QuickLink. Робот снимает поверхность, считает её геометрию и выполняет
операцию с учётом этой геометрии.

**Робот делает несколько процессов на одном железе** (одна рука, одна камера) — пользователь
выбирает процесс на сайте (переключатель в синей полосе панели):
- **штукатурка стен** — работает (скан → карта высот → план слоя → траектория);
- **фрезеровка** — рука как фрезер по G-code (UCS детали, ноль, проверка кинематики, запуск); есть карта Z, контрольные касания,
  ServoEsJ и автономный повтор. Подробности — `rawshan/processes/milling/README.md`;
- **покраска деталей машин** — есть **автоматический скан детали со всех сторон** (`rawshan/scan/object/`,
  `docs/object_scan.md`), **планировщик траектории распыления** по облаку скана
  (`rawshan/processes/paint/spray_path.py`) и **запуск на роботе** (очередь MoveL + клапан через DO бокса,
  `process.py` / `run.py`, на железе не проверено); подробности — `rawshan/processes/paint/README.md`.

Поэтому общий код (железо, калибровки, скан, безопасность, станция) лежит отдельно от
процессов и никогда их не импортирует, а процессы не импортируют друг друга.

Это центральный репозиторий всего ПО робота плюс накопленные исследования (свои и сторонние).

## Структура

Один Python-пакет `rawshan/`, разложенный по слоям. Слой импортирует только слои **выше** по
списку; это проверяет `tests/test_layers.py` (он же: процесс не импортирует процесс, станция знает
процессы только через `processes/registry.py` + `base.py`, каждый пакет процесса есть в реестре, нет
`sys.path` внутри пакета и импорта `apps/`/`experiments/` из пакета).

```
rawshan/                      ← корень репозитория
├── rawshan/                  ПАКЕТ. Импорт: from rawshan.scan.relocalize import relocalize
│   ├── core/       0  paths.py — ЕДИНСТВЕННОЕ место, знающее раскладку файлов (calib/, data/);
│   │                  plane.py (RANSAC-плоскость); migrate.py — перенос данных со старой раскладки
│   ├── hw/         1  железо, о задаче не знает:
│   │   ├── camera/    ferret_camera (драйвер), frame_processing (усреднение, IR-шумодав, облако,
│   │   │              colorize_depth), camera_color (цвет на сетку глубины), depth_pattern (волна),
│   │   │              body (что висит на фланце — капсулы корпуса камеры, крепления, запястья)
│   │   ├── arm/       elfin_arm, modbus_bridge, elfin_kinematics (E10-L по URDF: FK/IK, пределы, сингулярности —
│   │   │              для симуляции); __init__ кладёт vendor/elfin-sdk (CPS) в sys.path
│   │   └── tool/      quicklink (замок), tool_station (взять/вернуть инструмент), actuators (клапан на DO
│   │                  бокса; станция гасит при любом конце задания)
│   ├── calib/      2  board, calib_color, collect, solve (hand-eye), color_depth, to_base
│   │                  (цепочка карта скана → база робота), wall_axis_calibration
│   ├── scan/       3  scan_region (сетка, досягаемость, макс. область), capture (захват + фоновые
│   │                  процессы), wall_scan_checkpoint1 (цикл скана), pose_graph_stitch, seam_adjust,
│   │                  wall_heightmap, patch_merge, relocalize, camera_axes, saved_shots,
│   │                  relief (мелкие неровности), map_view (карта для клика); wall_heightmap — и файлы
│   │                  heightmap.npz (load_heightmap / save_heightmap_npz)
│   │   └── object/    скан ОБЪЕКТА со всех сторон сам (деталь на столе; целая машина — заложено):
│   │                  voxels (что известно о пространстве, граница), model (кадры в базу + ICP, облако;
│   │                  деталь = подтверждённое 2 кадрами связное ядро — против призраков Ferret),
│   │                  cloud (быстрый кадр → точки, без шумодава стены), mesh (сетка: кадры в TSDF —
│   │                  UniformTSDFVolume, Scalable в нашей сборке Open3D пустой; mesh.ply + mesh.bin),
│   │                  planner (следующий вид), safety (поза / переезд: корпус против стола и детали),
│   │                  job (задание станции), table, store,
│   │                  stands (несколько стоянок робота — на будущее), sim (стол+деталь+камера для тестов)
│   ├── motion/     4  standoff_safety (дистанция, препятствия, регулятор), standoff_calibration
│   │                  (сохранение калибровки осей), scan_guard (препятствие впереди), arm_route (проверка
│   │                  маршрута через IK, «едем только где рука уже была», наведение на точку карты)
│   ├── processes/  5  base.py — что процесс для станции (крючки); registry.py — список процессов;
│   │   │              по пакету на процесс, друг друга не импортируют:
│   │   ├── plaster/   process.py (PlasterProcess: команда traj_dry, живой вид прогона, сверка стены,
│   │   │              итог скана без «не стены»), fill_plan, trajectory, plumb, report, surface3d,
│   │   │              wall_project, path_follow (мазки → маршрут камеры)
│   │   ├── milling/   machine (панель 8100), process (станция), ucs, gcode, check, stream,
│   │   │              twist (четвёртая точка), surface, surface_camera, guided (карта Z и обход)
│   │   └── paint/     PaintProcess (траектория → проверка IK → прогон в воздухе → покраска), spray_path (облако
│   │                  скана → ходы пистолета; модель плёнки), run (→ очередь MoveL + точки клапана), README
│   └── station/    6  service.py — RawshanService: один поток владеет камерой и рукой; общее для всех
│                      процессов + активный процесс (select_process). Процессы знает только через registry
│       └── sim/       СИМУЛЯЦИЯ станции без робота и камеры (docs/simulation.md): SimArm (рука: SpeedL,
│                      MoveL, очередь, ServoEsJ, DO бокса), SimCamera (картинка лучами по сцене + hand-eye),
│                      world (сцены: стена штукатурки, деталь на столе), SimQuickLink
├── apps/web/                 веб-панель: server.py (FastAPI поверх пульта Huayan, общие маршруты) +
│                             paint/ и routes/paint_sim.py — симулятор движения и слоя при --sim
│                             static/obj3d.js — 3D-просмотр сетки скана детали (three.js из vendor/) +
│                             routes/<процесс>.py (маршруты процесса: plaster — план, стены, отчёт…) + static/
├── apps/mill/                приложение фрезеровщика (порт 8100, рука и опциональная Ferret, без станции): server.py
│                             (родной пульт + плитка Milling), service.py (поток, heartbeat, джог) поверх
│                             rawshan/processes/milling/machine.py; общий сервер в это время не запускать.
│                             Первый запуск маркером — docs/milling_step5_checklist.md
├── experiments/              испытательные проги (могут импортировать пакет, пакет их — никогда):
│   ├── ferret/               точность камеры (отчёт PDF, рекомендуемая дистанция 260 мм), single_shot UI,
│   │                         live_scanner (ICP/TSDF)
│   ├── elfin/                пробы руки, QuickLink, IK, ql.py
│   ├── sim/                  run_cycle.py — цикл станции, plaster_cycle.py — сканы и коррекция,
│   │                         plaster_motion.py — кадры IK, plaster_preview.py — слой и объём,
│   │                         plaster_physics.py — смесь и правило, plaster_whole.py — стена и позиции
│   ├── paint/                audit_scan.py — контроль скана, orientation.py — подбор поз,
│   │                         playback.py — кадры и слой для веб-просмотра, fixtures/ — демоданные
│   ├── object_scan/          coverage.py — покрытие скана детали в симуляторе по граням (верх, стенки, низ у стола)
│   ├── milling/              ucs_try.py — UCS на контроллере против нашего расчёта (рука не двигается);
│   │                         gcode_preview.py — G-code → итог + 3D-страница; samples/ — примеры .nc
│   └── wall_scan/            скан стены без веба (run_wall_scan), офлайн-пересшивка, сравнение сканов,
│                             калибровка волны глубины, пересборка карт
├── tests/                    автотесты без робота: .\.venv\Scripts\python.exe -m unittest discover -s tests
├── calib/                    калибровки ЭТОГО робота: камера и hand-eye — в git; наученное на месте
│                             (saved_calibration, aim_correction, point_checks, tool_slots) — нет
├── data/                     что сделал робот, НЕ в git: runs/ (сканы <YYYYmmdd_HHMMSS>), walls/,
│                             handeye_runs/, color_calib_views/, logs/
├── docs/                     quicklink.md (QuickLink: проверка, карта памяти), handeye.md, img/
├── vendor/                   orbbec-sdk (исходники форка под Ferret, для справки), elfin-sdk (CPS)
└── research/                 исследования, не привязанные к модулю (рынок роботов-штукатуров и т.п.)
```

В общем слое есть два пути. Для стены строится карта отклонений от плоскости.
Для криволинейных деталей на столе в `rawshan/scan/object/` строится объёмная модель.
См. [скан стены](../rawshan/scan/README.md) и [скан детали](object_scan.md).

## Как устроен процесс (`rawshan/processes/base.py`)

- `name`, `title`, `summary`, `ready`, `uses_wall_scan`, `commands` (имя → разрешённые аргументы JSON);
  команда процесса — метод `cmd_<имя>`; сервер берёт белый список из реестра.
- Крючки, которые зовёт станция: `snapshot()` (ключи в состояние для панели), `frame_tick(pose)`,
  `draw_overlay(img)`, `before_route_step(job)`, `route_done_text(job)`, `on_scan_saved(run_dir, hm,
  result)` (числа и heightmap.png скана по-своему: штукатурка — без «не стены»), `on_select/on_deselect`.
- Процесс двигает руку только через задание станции (`st._scan`, `st._move_step`, `st._long_move_ok`,
  `st._abort_scan`) — тогда на него действуют СТОП, heartbeat, препятствие в кадре и обработка ошибок.
- Новый процесс: пакет `rawshan/processes/<имя>/` + строка в `registry.py` (+ при нужде
  `apps/web/routes/<имя>.py` и разделы панели). В станции ничего менять не надо.

## Происхождение rawshan/hw/camera

Перенесён из `D:\Desktop\OrbbecSDK_v2_WIN-cr-scan-ferret-win-v2.10.6\MYTESTS\02_3d_scanner\`
(форк Orbbec SDK v2 с Windows-патчем под камеру CR-Scan Ferret). Тот репозиторий
остаётся источником истории самого патча SDK/DLL (почему камеру не видит стандартный
SDK, вендорные XU-команды активации проектора, бинарный патч `ob_frame_processor.dll`
и т.д.) — полные исходники скопированы в `vendor/orbbec-sdk/` для справки, но
исходный репозиторий с его `CLAUDE.md` остаётся источником истины по истории порта.

**Важно:** RTAB-Map / pybind11-мостик (`D:\robosoftware\rtabmap_bridge`, обсуждался в
исходном OrbbecSDK-форке как возможное будущее направление) сюда сознательно НЕ
переносился — он остаётся отдельным, незавершённым экспериментом в своём месте, не
частью Rawshan.

## Куда класть что дальше

- Код, нужный больше чем одному процессу → в свой слой пакета (`hw/`, `calib/`, `scan/`,
  `motion/`). Нужное только одному процессу → `rawshan/processes/<процесс>/`.
- Новый процесс → `rawshan/processes/<имя>/`; он может импортировать любые
  общие слои, но не другой процесс. Если двум процессам нужно одно и то же — это опускается в
  общий слой.
- Путь к файлу данных или калибровки → только через `rawshan.core.paths` (`RUNS_DIR`,
  `WALLS_DIR`, `calib_file(...)`), никогда относительно `__file__`.
- Испытательная прога / стенд → `experiments/<тема>/`. Если её кусок понадобился сервису —
  перенести кусок в пакет, а прогу заставить импортировать его оттуда (как `scan/capture.py`).
- Исследование чужого проекта/статьи/подхода → `research/<topic>.md`.
- **Решения, обсуждения, открытые вопросы сессии** → `PROJECT_LOG.md` (корень репо).
  Это не changelog кода (это git) и не статичная справка по структуре (это сам
  docs/architecture.md) — это хронологический журнал **почему** принято решение, какие
  альтернативы рассматривались/отклонены, что осталось открытым. Писать периодически
  по ходу сессии, не только в конце. Новая запись — `## YYYY-MM-DD — заголовок темы`.
  Старые записи не переписывать: пути в них верны на свою дату (до 02.12 — `modules/...`).

## Важно для будущих сессий

- **`.venv/` включён в git сознательно** (решение пользователя, не стандартная
  практика для venv — обычно это только `requirements.txt`). Причина: внутри него
  запатченные DLL (`OrbbecSDK.dll`/`ob_frame_processor.dll` в site-packages
  `pyorbbecsdk2`), которые иначе пришлось бы патчить заново на каждой машине —
  см. `vendor/orbbec-sdk/` или исходный форк-репозиторий за процедурой патча, если
  venv всё же придётся пересоздавать. В нём же `rawshan_repo.pth` — через него виден пакет;
  при пересоздании venv положить его обратно (одна строка `../../..`).
- **`.venv/pyvenv.cfg` НЕ в git** (2026-11-23): в нём абсолютный путь к базовому
  Python, который на каждом компьютере свой. Его пишет `setup_venv.ps1` (ищет Python
  3.12 x64: реестр PEP 514, `C:\Python312`, `%LOCALAPPDATA%\Programs\Python\Python312`);
  `Rawshan.cmd` вызывает его сам, если `.venv` не стартует. Python нужен именно x64
  (`win-amd64`) — пакеты в `.venv` собраны под него; на ARM64-Windows работает через эмуляцию.
- **macOS** (2026-12-05, `docs/mac.md`): Windows-`.venv` на Mac не работает, там своё окружение
  `.venv-mac` (не в git) — его делает `setup_mac.sh` (Homebrew python@3.12/cmake/libusb,
  `requirements-mac.txt`, сборка `vendor/orbbec-sdk` в `build/orbbec-sdk` и подмена `libOrbbecSDK` в
  `pyorbbecsdk`, расширения форка + патч `libob_frame_processor.dylib` скриптом
  `setup/mac/patch_frameprocessor.py`: x86_64 — те же байты `08 08 09 08`, arm64 — `movk wN,#0x809,lsl#16`
  → `#0x69c`, затем `codesign -s -`). Запуск — `Rawshan.command` (`--sudo`, если macOS не отдаёт камеру).
  Тот же скрипт работает на Linux. Новый пакет в Windows-`.venv` → добавить и в `requirements-mac.txt`.
- Всё запускается из корня репо одним venv: `.\.venv\Scripts\python.exe apps\web\server.py`,
  `.\.venv\Scripts\python.exe experiments\wall_scan\run_wall_scan.py`,
  `.\.venv\Scripts\python.exe -m rawshan.calib.collect` (модули пакета с `main()` — через `-m`).
- **Скан детали** (`rawshan/scan/object/`, `docs/object_scan.md`): нужен «Запомнить стол»
  (`calib/object_table.json`); логику обхода проверять в симуляторе `rawshan/scan/object/sim.py`
  (стол + деталь мешами, камера с дальностью Ferret 17–34 см) — тесты `tests/test_object_scan.py`.
  Безопасность поз и переездов — `safety.py`: всё на фланце капсулами (`hw/camera/body.py`, размеры не
  мерены, камеры CV нет — `calib/camera_body.json`), 10 см до стола, 6 см до детали, «столб» под деталью, переезд как MoveL (поворот
  по дуге). Калибровка СТЕНЫ (автокалибровка) скану детали не нужна и над столом не работает — нужен hand-eye.
- **Джог** (`station/service.py`, `_cmd_jog`): с hand-eye «к поверхности» = вдоль оси камеры (стол сверху —
  как стена); пусто в кадре → ползёт (дальше 34 см) или не пускает (пропало в последние 20 см); у процесса со
  сканом детали и запомненным столом — стоп, когда корпус в 10 см от стола. В `tests/fakes.py` стена вдоль +X
  при фланце rpy 0 не сходится с настоящей hand-eye — там `svc._jog_X = None`; джог над столом —
  `tests/test_object_jog.py`.
- **Симуляция** (`rawshan/station/sim/`, `docs/simulation.md`): `apps\web\server.py --sim [wall|box|hood|step|panel]`
  или `Rawshan-sim.cmd` — вся станция и панель без робота и камеры. Включается только явно: `RAWSHAN_SIM` →
  `rawshan.core.paths` кладёт всё в `data/sim/` (свои `calib/`, `runs/`, `objects/`), калибровки и сканы робота
  не трогает. Рука там — **Elfin E10-L по URDF Huayan** (`rawshan/hw/arm/elfin_kinematics.py`: FK/IK, пределы
  контроллера, сингулярности; ход в сингулярность / за предел — стоп с ошибкой как у контроллера; с роботом не
  сверено — `experiments/elfin/kin_check.py`). Поддельная рука тестов (`tests/fakes.py` FakeArm) — это `SimArm`
  без кинематики (`kin = None`, фальшивые суставы). Пакет грузится без `pyorbbecsdk` (SDK камеры импортируется только при настоящем
  подключении; `Intrinsics`/`RGBDFrame` — в `hw/camera/intrinsics.py`). Пулы рабочих процессов — `spawn` везде
  (на Linux `fork` зависал на потоках Open3D).
- **Старая раскладка** (`modules/...`, `robot/`): веб-сервер при старте сам переносит данные
  компьютера в `data/` и `calib/` (`rawshan.core.migrate`, ничего не перезаписывает). Вручную:
  `.\.venv\Scripts\python.exe -m rawshan.core.migrate`.
- **QuickLink (смена инструмента)** работает через RS485 руки, проверен на железе
  2026-11-25: lock 0,67 с, unlock 0,25 с, деталь берёт и отпускает. Подробности —
  `docs/quicklink.md`. Главное:
  - на `lock()` контроллер почти всегда отвечает ложной ошибкой **40062** (ждёт ответа
    всего ~0,2 с, а замок закрывается за ~0,8 с). Поэтому `_write_coil_confirmed()`
    после ошибки опрашивает coil до 2 с и не верит коду ошибки — не убирать;
  - coil писать только 0xFF00 / 0x0000 (запись «1» не работает, 40059);
  - 40063 = несуществующий адрес; рабочие адреса: coil 0 замок, coil 1 питание,
    holding 0 температура, holding 1 прошивка.
- **Hand-eye** (2026-11-25) — всё в `docs/handeye.md`. Главное: на ИК-картинке доска не
  читается (точки проектора), поэтому калибруется **цветная** камера (её K и искажения —
  `rawshan/calib/calib_color.py`); цветной кадр растянут 720 → 800 строк (fy/fx ≈ 1,11 — так и
  должно быть). `calibrateHandEye` в OpenCV 5.0 из `.venv` нет — свой Park–Martin в `solve.py`.
  Файлы калибровки (`calib/color_intrinsics.json`, `calib/hand_eye.json`, `calib/color_depth.json`)
  в git с 26.11 — они для текущего крепления камеры на фланце; после перестановки камеры их надо
  снять заново (сессии сбора — `data/handeye_runs/`, вне git).
