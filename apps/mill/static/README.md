# Фрезеровка в браузере

[Карта проекта](../../../docs/README.md)

mill.js связывает элементы панели с API. Для страницы снятия материала начните с material.js. Фоновый расчёт выполняет material-worker.js, отображение разделено между material-view.js, material-surface.js и material-arm.js. Для диагностики проверьте программу, режим поверхности и параметры инструмента в ответе API до анализа сцены.

## Проверка и связи

[test_milling_material.py](../../../tests/test_milling_material.py) · [test_milling_service.py](../../../tests/test_milling_service.py)

[scan-z](../README.md)
