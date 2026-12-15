# Отдельный фрезеровщик · 8100

[Подбор ServoEsJ, адаптивные касания и журнал](../../docs/milling_lab.md#панель-фрезеровщика). Команда `tune` рассчитывает варианты в фоне, `use_tuning` проверяет токен и сбрасывает проверку пути. `surface_adaptive` принимает 5, 7 или 2 для дополнения пяти. Последний завершённый архив доступен через `GET /mill/api/trace/{id}.zip`.

[Карта проекта](../../docs/README.md)

Страница `/mill/` использует `static/mill.js`. FastAPI в `server.py` принимает запросы. `MillService` в `service.py` обслуживает очередь, связь с рукой, ручное перемещение и вызовы `Machine.tick()`. Ferret открывается по запросу. Стандартный запуск работает с оборудованием.

## Симулятор · 3D

[Управление и режим «Кино»](../../rawshan/processes/milling/README.md#снятие-материала-в-3d).
`GET /mill/api/material` читает опубликованный снимок, G-code и период потока. Никаких
дополнительных запросов к контроллеру. При смене установки и лимитов iframe закрывается.
[Модули сцены](static/README.md#время-и-ракурсы).

При нажатии [Анализ](../../rawshan/processes/milling/README.md#анализ-в-3d)
добавляется `review=true`. Сцена сверяет входные данные с уже открытым планом.
Оптимизация доступна только в симуляторе. Отдельной команды движения нет.

## Команды и состояние

Относительно `/mill/api/` браузер читает `GET state`, посылает `POST heartbeat` и `POST cmd/{name}`. Список аргументов задают `SERVICE_COMMANDS` и `machine.COMMANDS`. Состояние станка находится в `machine`, сообщения в `messages`. Сопоставляйте команду с ревизией состояния и владельцем удержания. Частота опроса браузера и период ServoEsJ независимы.

## От программы до движения

`programs` и `program` обслуживают список и файлы G-code. В пакете milling за разбор отвечает `gcode.py`, за координаты — `ucs.py` и `tcp.py`. После задания UCS и нуля выбирают поправку поверхности. `scan_map.py` собирает карту, `guided.py` управляет обходом. Кадр доступен через `surface/{rev}.jpg`. После применения карты требуется проверка пути. `check.py` оценивает достижимость, `stream.py` формирует команды, `servo.py` рассчитывает отсчёты потока.

## Что смотреть при ошибке

Если страница показывает старый кадр, сравните ревизию со снимком сервиса. При отказе касания проверьте фазу обхода, ориентацию и отклонение XY. При остановке потока сохраните диагностику, строку программы и ответ контроллера. Для предпросмотра проследите `GET material` до `material.py`, затем до `static/material-worker.js` и `material-view.js`. Расчёт снятия материала не подтверждает достижимость.

## Проверка и связи

[test_mill_service.py](../../tests/test_mill_service.py) · [test_milling_machine.py](../../tests/test_milling_machine.py) · [test_milling_cycle.py](../../tests/test_milling_cycle.py) · [test_milling_scan.py](../../tests/test_milling_scan.py) · [test_milling_servo.py](../../tests/test_milling_servo.py)

[milling](../../rawshan/processes/milling/README.md) · [milling_surface.md](../../docs/milling_surface.md) · [milling](../../experiments/milling/README.md)
