# Автономный цикл фрезеровки

[Касание по силе](../../docs/milling_probe.md) проверяется автономно через `python -m experiments.milling.probe_sim --size 5`. Отдельный `probe_read.py` предназначен для статистики F/T на неподвижной руке с явным адресом контроллера. На оборудовании пока не проверен. Автоматический поиск касания в панели отключён.

Для старта без личного снимка возьмите [учебную стену](wall_sim.json). Те же четыре условных касания и ограничение холостого хода используются в тестах. Этот файл предназначен только для модели.

[Полный пример герба А4](../../docs/milling_integration.md#как-повторить) использует `--scene foam_gap` для пропуска в первом проходе и `--verify 3` для трёх новых точек после подгонки. Повторный маршрут строится только при разрешении планировщика. В `--scene hole` пропуск сохраняется. В JSON сверяйте `survey.initial_missing`, `extra_frames`, `missing`, `verification` и ошибку на пути.

[Примеры запуска и сравнение профилей](../../docs/milling_lab.md#воспроизведение). Для короткой проверки карты используйте `--survey-only`, для полного опыта добавьте `--profile balanced --stress jitter --trace-dir build/traces`. Анализатор `trace_report.py` читает готовый ZIP без запуска движения.

Для [сравнения времени и зазоров](../../docs/milling_lab.md#как-повторить-сравнение)
добавьте `--optimize --preview build/review.html`. Вариант проходит тот же имитатор CPS.
Команда `--optimize` добавляет к JSON поле `optimization` и событие `sim_optimization`
в журнал. В HTML оба плана доступны через «Анализ», просмотр начинается с исходного.

[Карта проекта](../../docs/README.md)

[3D-симулятор](../../rawshan/processes/milling/README.md#снятие-материала-в-3d) экспортируется
через `--preview result.html` вместе с картой и планом прогона, включая период и подъём.
Для уже имеющегося JSON используйте `python -m experiments.milling.material_preview part.nc result.html --state state.json`.
Автономный HTML открывается без сервера в браузере с WebGL.

Используйте `servo_cycle_sim.py` из корня проекта. Он восстанавливает четыре касания UCS по JSON состояния, загружает программу во временный каталог, выполняет проверку и передаёт поток приёмнику CPS в памяти. Вариант `--scan` подключает модель поверхности из `scan_cycle_sim.py` и пять касаний.


```sh
python -m experiments.milling.servo_cycle_sim part.nc --state state.json --scan --preview result.html
```

Замените имена файлов своими. Нужны четыре точки, поза фланца, параметры движения и скорость. HTML должен быть новым файлом. `--seed-j6` задаёт исходное приближение модели. Для повтора герба использовали 5. Исходный G-code и снимок оператора могут отсутствовать в Git.

Читайте результат по порядку. `survey` содержит покрытие и ошибку относительно виртуальной поверхности. `counts` и `worst` описывают проверку. При `blocked` выясните причину отказа. В выполненном цикле `samples` и `packets` показывают объём передачи, `metrics.transitions` — пики рывка на переходах, `plan_s` — время плана. HTML показывает расчёт снятия материала. Скрипты с именами `*_try` проверяйте отдельно перед любым запуском.

## Проверка и связи

[test_milling_cycle.py](../../tests/test_milling_cycle.py) · [test_milling_servo.py](../../tests/test_milling_servo.py) · [test_milling_scan.py](../../tests/test_milling_scan.py)

[milling](../../rawshan/processes/milling/README.md) · [milling_surface.md](../../docs/milling_surface.md)
