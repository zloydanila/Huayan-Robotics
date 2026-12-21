# Карта Rawshan

Начните с [состояния проекта](status.md) для планирования или [запуска на ПК](pc_start.md) для работы в панели. Для изменения кода выберите **один** маршрут ниже и откройте README нужного звена. [Архитектура](architecture.md) описывает границы слоёв, [AGENTS.md](../AGENTS.md) задаёт порядок работы.

## Маршруты по задаче

- **Ferret** · [Автообход 20 ракурсов](ferret_recalibration.md#автообход-на-столе-в-s189) · [Повторная привязка камеры и кончика в Windows](ferret_recalibration.md) · [Разбор расхождений герба А4](ferret_recalibration.md#что-произошло-в-скане-20261221_114553_mill).
- **Windows S18.9** · [Проверка на установке по шагам](milling_s185.md) · [Запуск отдельной ветки](pc_start.md#проверка-s185) · [Почему не хватает 48 запросов/с](milling_servo10.md#проверка-на-windows-в-s185) · [Пересчёт кадров](milling_rescan.md#повторное-использование-кадров) · [Досъёмка и новые углы UCS](milling_rescan.md#расширение-ucs-по-ferret) · [Подбор нуля XY по скану](milling_rescan.md#примерка-нуля-по-краю) · [Рисунок на карте Ferret](milling_rescan.md#когда-в-кадре-край-заготовки).

- **Поток 10 мс**. [Два варианта расчёта в панели](milling_servo10.md#сравнение-в-панели) · [Сравнение веток и времени на гербе А4](milling_servo10.md) · [время ответа IK в панели](milling_servo10.md#что-смотреть-в-панели).

- **Неожиданный X+, отказ карты или медленный Поток**. [Сверка осей](milling_surface.md#автоматический-обход-ucs-и-сетки-z) · [спорные кадры](milling_rescan.md#если-кадры-расходятся) · [разбор герба](milling_integration.md#герб-на-столе-и-задержки-контроллера).

- **Объединённая фрезеровка**. [Сквозной прогон герба А4 и сравнение](milling_integration.md) · [панель без оборудования](milling_prep.md) · [досъёмка и проверка высоты](milling_rescan.md).
- **Фрезеровка**. Панель 8100 → UCS и ноль → [карта Z и контроль](milling_surface.md) → проверка пути → ServoEsJ → [отчёт симулятора](../experiments/milling/README.md). Для 3D ищите раздел «Снятие материала» в пакете milling.
- **Обход стола и контакт**. [Сторона оператора и высота ожидания](milling_surface.md#автоматический-обход-ucs-и-сетки-z) · [когда пропустить распознавание](milling_stock.md#когда-можно-пропустить) · [модель щупа и чтение F/T](milling_probe.md).
- **Покраска**. Общая станция → [скан предмета](object_scan.md) → облако и сетка → план распыления → [модель покрытия](simulation.md). В интерфейсе смотрите apps/web/paint, в расчётах experiments/paint.
- **Штукатурка**. Скан стены → сшивка и карта высот → расчёт слоя → проходы → стена с проёмами и перестановками. Интерфейс находится в apps/web/plaster, модели в experiments/sim.
- **Систематическая ошибка координат**. Уточните режим и активный каталог калибровок, затем [привязку камеры](handeye.md), оси детали и TCP. Если отсутствует сам кадр, начните с драйвера камеры и [настройки Mac](mac.md).
- **Оборудование**. [Чек-лист выезда](robot_test_checklist.md) и [QuickLink](quicklink.md). Результаты симуляции и испытания на установке фиксируются отдельно.

- [**Динамика, зазоры и оптимизация времени**](milling_lab.md#анализ-траектории-и-зазоров). Разбор пиков в 3D и сравнение А4.
- [**Журналы, адаптивные касания и подбор ServoEsJ**](milling_lab.md). Сравнение на гербе А4, разбор задержек и архива, работа с опорой карты Z.

## Указатель пакетов

| Каталог | Назначение |
|---|---|
| [apps/mill/static](../apps/mill/static/README.md) | Фрезеровка в браузере |
| [apps/mill](../apps/mill/README.md) | Отдельный фрезеровщик · 8100 |
| [apps/web/paint](../apps/web/paint/README.md) | Интерфейс покраски |
| [apps/web/plaster](../apps/web/plaster/README.md) | Интерфейс штукатурки |
| [apps/web/routes](../apps/web/routes/README.md) | Маршруты веб-панели |
| [apps/web/static](../apps/web/static/README.md) | Общая панель и 3D |
| [apps/web](../apps/web/README.md) | Панель станции и HTTP API |
| [apps](../apps/README.md) | Запуск приложений |
| [calib](../calib/README.md) | Калибровки установки |
| [experiments/elfin](../experiments/elfin/README.md) | Опыты с Elfin |
| [experiments/ferret/live_scanner](../experiments/ferret/live_scanner/README.md) | Просмотр потока |
| [experiments/ferret/precision](../experiments/ferret/precision/README.md) | Повторяемость глубины |
| [experiments/ferret/single_shot](../experiments/ferret/single_shot/README.md) | Одиночный кадр |
| [experiments/ferret](../experiments/ferret/README.md) | Опыты с Ferret |
| [experiments/milling](../experiments/milling/README.md) | Автономный цикл фрезеровки |
| [experiments/object_scan](../experiments/object_scan/README.md) | Охват поверхности детали |
| [experiments/paint](../experiments/paint/README.md) | Проверка покрытия |
| [experiments/sim](../experiments/sim/README.md) | Циклы станции и стена |
| [experiments/wall_scan](../experiments/wall_scan/README.md) | Повтор обработки стены |
| [experiments](../experiments/README.md) | Эксперименты и автономные проверки |
| [rawshan/calib](../rawshan/calib/README.md) | Расчёт калибровок |
| [rawshan/core](../rawshan/core/README.md) | Пути, данные и общая геометрия |
| [rawshan/hw/arm](../rawshan/hw/arm/README.md) | Рука Elfin и CPS |
| [rawshan/hw/camera](../rawshan/hw/camera/README.md) | Камера Ferret |
| [rawshan/hw/tool](../rawshan/hw/tool/README.md) | Смена инструмента и исполнительные устройства |
| [rawshan/hw](../rawshan/hw/README.md) | Оборудование и драйверы |
| [rawshan/motion](../rawshan/motion/README.md) | Перемещения и ограничения |
| [rawshan/processes/milling](../rawshan/processes/milling/README.md) | Фрезеровка, UCS, ServoEsJ и снятие материала |
| [rawshan/processes/paint](../rawshan/processes/paint/README.md) | Покраска деталей |
| [rawshan/processes/plaster](../rawshan/processes/plaster/README.md) | Штукатурка и перестановка руки |
| [rawshan/processes](../rawshan/processes/README.md) | Контракт технологических процессов |
| [rawshan/scan/object](../rawshan/scan/object/README.md) | Скан предмета |
| [rawshan/scan](../rawshan/scan/README.md) | Скан стены и сшивка |
| [rawshan/station/sim](../rawshan/station/sim/README.md) | Модель станции |
| [rawshan/station](../rawshan/station/README.md) | Общая станция |
| [rawshan](../rawshan/README.md) | Исполняемый код Rawshan |
| [research](../research/README.md) | Исследования и источники |
| [setup/mac](../setup/mac/README.md) | Ferret на macOS |
| [setup](../setup/README.md) | Окружение и диагностика |
| [tests](../tests/README.md) | Проверки без оборудования |
| [vendor](../vendor/README.md) | Сторонние компоненты |

## Как поддерживать документацию

В README пакета храните назначение, путь данных, точки входа, ограничения и проверки. В профильной инструкции описывайте действия оператора. При смене поведения обновляйте соответствующий раздел и [сводку](status.md). Для истории решения ищите название модуля или дату в [журнале](../PROJECT_LOG.md). Датированные передачи смены и результаты опытов отражают состояние в момент записи.
