# Расчёт калибровок

[Карта проекта](../../docs/README.md)

Для привязки камеры к фланцу нужны соответствующие друг другу позы руки и наблюдения мишени. `board.py` описывает мишень, `collect.py` собирает наблюдения, `solve.py` вычисляет преобразование, `to_base.py` переносит измерения в базу руки.

Цветовое изображение и глубина имеют отдельные параметры. Для их связи смотрите `calib_color.py` и `color_depth.py`. Оси стены определяются в `wall_axis_calibration.py`. Локальная UCS заготовки рассчитывается в milling/ucs.py.

Проверяйте направление преобразования, единицы длины и соответствие кадра позе. Систематическая ошибка, зависящая от поворота фланца, требует проверки привязки и крепления. Для повторного расчёта сохраняйте исходную сессию и предыдущую версию результата.

## Проверка и связи

[test_handeye.py](../../tests/test_handeye.py) · [test_handeye_collect.py](../../tests/test_handeye_collect.py) · [test_handeye_depth.py](../../tests/test_handeye_depth.py) · [test_handeye_solve.py](../../tests/test_handeye_solve.py)

[handeye.md](../../docs/handeye.md) · [calib](../../calib/README.md)
