# Оборудование и драйверы

[Карта проекта](../../docs/README.md)

В `arm/elfin_arm.py` находится связь с CPS, в `arm/elfin_kinematics.py` — геометрическая модель, в `arm/modbus_bridge.py` — обмен Modbus. Сравнивая расчёт и измерения, различайте углы суставов, позу фланца и рабочую точку.

В `camera/ferret_camera.py` начинается получение кадров Ferret. Для проверки глубины нужны профиль потока, внутренние параметры и обработка кадра. За привязку камеры к руке отвечает пакет calib. Смена оснастки и её исполнительные устройства вынесены в tool.

Для разбора ошибки сначала определите уровень отказа. Отсутствие кадров проверяют в драйвере, геометрический сдвиг — в калибровках, неверную последовательность операций — в сервисе и процессе.

## Проверка и связи

[test_elfin_kinematics.py](../../tests/test_elfin_kinematics.py) · [test_servo_esj_protocol.py](../../tests/test_servo_esj_protocol.py) · [test_quicklink.py](../../tests/test_quicklink.py)

[architecture.md](../../docs/architecture.md) · [handeye.md](../../docs/handeye.md) · [quicklink.md](../../docs/quicklink.md)
