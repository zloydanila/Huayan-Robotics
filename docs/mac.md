# Rawshan на Mac

[Отдельные программы и проверки](pc_start.md). Для модели стены откройте [Plaster-sim.command](../Plaster-sim.command) на порту 8140.

**Быстрый запуск покраски без оборудования.** После установки откройте
[Paint-sim.command](../Paint-sim.command). Он запускает локальную симуляцию на
[127.0.0.1:8130](http://127.0.0.1:8130/rawshan/paint/). В дополнительном рабочем дереве
Git скрипт может взять `.venv-mac` из основного каталога. Для завершения нажмите Ctrl+C
в окне запуска. [Управление 3D-просмотром](simulation.md#покраска-3d).

Вся программа (веб-панель, рука Elfin, камера CR-Scan Ferret, скан, процессы) запускается на macOS —
Apple Silicon (M1–M4) или Intel, **macOS 13 и новее**. Windows-ноутбук и его `.venv` при этом не нужны.

## Установка (один раз, ~10–15 минут)

1. Поставить **Homebrew**, если его нет: команда с https://brew.sh в Терминале.
2. Склонировать репозиторий (как на Windows):
   ```bash
   git clone git@github.com:zloydanila/Huayan-Robotics.git rawshan
   cd rawshan
   git checkout claude/rawshan-dev
   ```
   `git lfs pull` на Mac не нужен: LFS-файл там один — `Open3D.dll` Windows-окружения.
3. Запустить:
   ```bash
   ./setup_mac.sh
   ```
   Скрипт сам:
   - ставит через Homebrew `python@3.12`, `cmake`, `libusb` (просит Xcode Command Line Tools, если их нет);
     свой Python 3.12 без глобальной установки (например, из [uv](https://docs.astral.sh/uv/): `uv python install 3.12`) —
     `PYTHON="$(~/.local/bin/uv python find 3.12)" ./setup_mac.sh`: тогда `python@3.12` из Homebrew не ставится,
     а `cmake` и `libusb` ставятся без обновления остальных пакетов Homebrew;
   - создаёт **`.venv-mac`** (не в git) с пакетами из `requirements-mac.txt` — те же версии, что в
     Windows-`.venv`;
   - **собирает Orbbec SDK из `vendor/orbbec-sdk`** (наш форк 2.10.6 с `FerretDevice`) под этот Mac и
     кладёт его в `pyorbbecsdk` вместо оригинального — на Windows ту же роль играет пропатченный
     `OrbbecSDK.dll`;
   - кладёт расширения форка под macOS и **патчит `libob_frame_processor.dylib`** (библиотека глубины,
     закрытая): Ferret вписывается вместо Gemini 210 — в x86_64-половине те же 4 байта, что в DLL, в
     arm64-половине — инструкция `movk` (6 мест, см. `setup/mac/patch_frameprocessor.py`); после патча
     библиотека подписывается заново (`codesign -s -`), иначе macOS её не загрузит;
   - в конце пишет версию SDK (**должна быть 2.10.6**) и список камер.

После `git pull`, если менялся `vendor/orbbec-sdk`: `./setup_mac.sh --rebuild`.

## Запуск

Двойной клик по **`Rawshan.command`** в Finder (или `./Rawshan.command` в Терминале) — как `Rawshan.cmd`
на Windows: поднимает сервер и открывает http://localhost:8000/ui/. При первом запуске сам вызывает
`setup_mac.sh`. Если Finder не даёт открыть файл («не удалось проверить разработчика») — правый клик →
Открыть, один раз.

Симуляция без робота и камеры (`docs/simulation.md`): `./Rawshan.command --sim` (или `--sim <сцена>`) — как
`Rawshan-sim.cmd` на Windows.

Остальные программы — тем же окружением:
```bash
.venv-mac/bin/python apps/web/server.py --no-robot
.venv-mac/bin/python experiments/wall_scan/run_wall_scan.py
.venv-mac/bin/python -m rawshan.calib.collect
.venv-mac/bin/python -m unittest discover -s tests
```
(в старых записях и докстрингах это `.\.venv\Scripts\python.exe ...` — на Mac то же самое через
`.venv-mac/bin/python`, пути через `/`).

## Сеть к роботу

Как на Windows: кабель Ethernet к контроллеру, у Mac статический адрес **192.168.157.3 / 255.255.255.0**
(Системные настройки → Сеть → адаптер Ethernet/USB-Ethernet → Подробнее → TCP/IP → Вручную).
Контроллер — 192.168.157.2. Порты 8000, 7001, 9999, 9977 на Mac свободны (AirPlay занимает 5000 и 7000,
не наши). Если macOS спросит «разрешить входящие подключения для python» — разрешить.

## Камера

- Ferret — только в **USB 3** (порт Mac или хаб/переходник USB-C с USB 3; синий разъём кабеля).
- Проверка без сервера:
  ```bash
  .venv-mac/bin/python -c "import pyorbbecsdk as ob; d=ob.Context().query_devices(); print(d.get_count(), d.get_device_by_index(0).get_device_info().get_name() if d.get_count() else '')"
  ```
  Должно быть `1 CR-Scan Ferret`.

### Проверка реального кадра

При свободной камере запустите [Ferret-check.command](../Ferret-check.command)
из Finder через Терминал. Скрипт запросит системное разрешение на камеру, затем
проверит ИК-кадр и глубину через SDK без робота. Снимки не сохраняются.
Успех отмечен строкой `Ferret OK`. Разрешение macOS само по себе не подтверждает
доступ libusb к устройству. При `uvc_open -3` проверьте доступ отдельно.

Если журнал libusb прямо требует права на захват USB, закройте приложения съёмки.
Сначала в корне проекта выполните `./Ferret-link.command && ./Ferret-depth-check.command --profiles-only`.
Первый шаг наблюдает USB без SDK. Второй через sudo читает профили глубины без
вызова запуска потока. Сверьте `Ferret PROFILES OK` и скорость после выхода.
Если камера исчезла или есть ошибки, не переходите к съёмке.
Если при запуске Y16 были разрывы USB, не повторяйте тест глубины. Сначала
[проверьте ИК отдельно](#проверка-ик-после-creality-scan).
Для первоначальной проверки глубины при стабильной связи на USB 3 используется `./Ferret-depth-check.command --depth`.
Если получены кадры, можно отдельно проверить совместный поток ИК и глубины.
Для разовой проверки откройте [Ferret-USB-check.command](../Ferret-USB-check.command).
Через sudo один раз запускаются Python из .venv-mac и SDK для Ferret 2bc5:069c.
Пароль вводится только в Терминале. Сервер, модуль руки и калибровки не используются.
`Ferret USB OK` подтверждает получение пакетов ИК и глубины с повышенными правами.
Точность данных и доступ из обычного процесса 8100 проверяются отдельно.

### Проверка ИК после Creality Scan

Сохраните проект и полностью завершите Creality Scan через ⌘Q. В корне проекта выполните

```bash
./Ferret-link.command && ./Ferret-depth-check.command --ir-only
```

Второй скрипт запускает только диагностику через sudo, печатает текущий режим камеры
и запрашивает один ИК-поток Y8 1280×800 при 20 кадрах/с. Смена режима, запуск Y16
и запись кадров не выполняются. Если профиля нет, тест сообщит об этом без подмены.
За 10 секунд ожидается около 200 кадров. Для `Ferret IR OK` нужно хотя бы 100
кадров с ненулевыми отсчётами. Проверьте также строку «USB после теста».
При потере USB остановитесь. Один ИК-поток не даёт карту Z.

В журнале Creality Scan на этом Mac при работе Ferret 1.2.7 зафиксированы
`In_scene Calibration`, два ИК-потока Y8 1280×800 и цвет 1280×720 при 20 кадрах/с.
В таком режиме правый ИК-канал использует интерфейс глубины. Диагностика
`--depth` отказывается запускать Y16 в режиме с именем Calibration.
В предыдущем сбое Y16 режим устройства не записан.

### Ferret отключается при запуске потока

Если macOS потеряла устройство и libusb вернул -4, переподключите только камеру.
Сначала [Ferret-link.command](../Ferret-link.command) проверяет скорость и постоянство
USB-сессии 48 опросами за ~12 секунд без SDK, sudo и подключения к роботу.
При обрывах не запускайте потоки. По одному проверьте штатный кабель, переходник
и питание по [инструкции Creality](https://wiki.creality.com/en/3d-scanner/troubleshooting/connection-error).
Для наших тестов выбран USB 3. Сама Ferret поддерживает и USB 2 с меньшей частотой кадров.

[Проверка глубины](../Ferret-depth-check.command) проверяет наличие Ferret и скорость
до запроса пароля. Затем через sudo запускает один доступный поток Y16 с минимальным
числом пикселей в секунду и проверяет USB после выхода. Для теста закройте другие
программы съёмки. Не подключайте руку. Успешный результат не проверяет второй
поток ИК или точность карты Z.

### Камера не находится / Permission denied

macOS отдаёт USB-камеру программе через libusb не всегда: системный драйвер UVC может держать
устройство. Orbbec для этого случая пишет запускать с правами администратора
([FAQ pyorbbecsdk](https://orbbec.github.io/pyorbbecsdk/source/7_FAQ/FAQ.html), раздел «Permission denied on macOS»).
По порядку:
1. Переподключить камеру, проверить командой выше.
2. Системные настройки → Конфиденциальность → **Камера**: включить Терминал (при первом обращении macOS
   спрашивает сам).
3. Запустить с правами: `./Rawshan.command --sudo` (спросит пароль Mac). Файлы, которые сервер при этом
   запишет (`data/`, `calib/`), после остановки возвращаются вашему пользователю.

## Что на Mac иначе, чем на Windows

| | Windows | Mac |
|---|---|---|
| окружение | `.venv` в git (готовые DLL) | `.venv-mac`, собирается `setup_mac.sh` |
| SDK камеры | пропатченный `OrbbecSDK.dll` из форка | тот же форк, собран на месте (`build/orbbec-sdk/`, не в git) |
| библиотека глубины | `ob_frame_processor.dll`, патч 6×4 байта | `libob_frame_processor.dylib`, патч 6 мест в каждой половине + подпись |
| запуск | `Rawshan.cmd` | `Rawshan.command` |
| «ноутбук от батареи» | GetSystemPowerStatus | psutil (работает везде) |

`pose_graph_stitch_gpu.py` (CUDA) на Mac не работает — CUDA на Mac нет; основной сшиватель — CPU,
он и используется по умолчанию.

## Вернуть оригинальный SDK Orbbec

Оригинальные файлы колеса лежат в `.venv-mac/lib/python3.12/site-packages/pyorbbecsdk/orbbec_wheel_orig/`.
Проще всего: `rm -rf .venv-mac build` и снова `./setup_mac.sh`.
