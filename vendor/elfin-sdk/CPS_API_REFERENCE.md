# Elfin / Huayan CPS.py — краткий справочник API

Сжатый пересказ `CPS.py` (6886 строк) и `HuayanRobot_Library_Python_V1.1.1.1_en.pdf`
(389 стр.) для быстрого поиска нужной функции без перечитывания оригиналов.
Собрано субагентами по секциям 2026-11-02. Источники — см. заголовок каждого раздела.

**Контекст проекта**: это справочник к манипулятору Elfin, который по roadmap
Rawshan (см. корневой `CLAUDE.md`) станет `modules/elfin/` — модулем, аналогичным
`modules/ferret/`, со своим стабильным API. Текущий этап — ferret (сканирование),
Elfin-модуль пока не начат. Этот документ — подготовка к тому этапу.

**Общий протокол** (не повторяется в каждом разделе): каждый `HRIF_*` метод
`CPSClient` строит ASCII-команду вида `Cmd,arg1,arg2,...;`, отправляет по TCP и
блокируется до ответа. Ответ: `nRet == 0` — успех, `nRet > 0` — код ошибки
(расшифровка через `HRIF_GetErrorCodeStr`). Функции-"чтения" принимают `result`
как **пустой список `[]`**, который SDK мутирует in-place (`clear()`+`extend()`) —
не ждите возврата значения, передавайте свежий `[]` каждый раз. Все значения в
`result` приходят как **строки** — нужно самостоятельно кастовать `float()`/`int()`.
`boxID` (0–4) — физический контроллер/бокс, `rbtID` (0–5) — робот/группа осей на
нём; в большинстве однороботовых установок оба — `0`.

---

## Содержание

1. [Connection, System & Box IO](#1-connection-system--box-io)
2. [IO, Motion Limits, Payload & Status Reads](#2-io-motion-limits-payload--status-reads)
3. [Kinematics, Coordinates (TCP/UCS) & Force Control](#3-kinematics-coordinates-tcpucs--force-control)
4. [Motion Commands (Jog, WayPoint, MoveJ/L/C/Z/E/S)](#4-motion-commands-jog-waypoint-movejlczes)
5. [Path/Trajectory Playback, Servo Streaming, Pose Tracking & Misc](#5-pathtrajectory-playback-servo-streaming-pose-tracking--misc)

---

## 1. Connection, System & Box IO

*Источник: CPS.py строки 159–1070 (`RbtFSM`, `RbtClient`, `PluginClient`, `CPSClient` части 1–4); PDF §3.1–3.4, стр. 5–73.*

### RbtFSM — конечный автомат состояний робота

Возвращается `HRIF_ReadCurFSM`/`HRIF_ReadCurFSMFromCPS` как `result[0]`.

| Val | State | Val | State |
|---|---|---|---|
| 0 | PreInitialize | 23 | Enabling |
| 1 | Initialize | 24 | Disable |
| 2 | ElectricBoxDisconnect | 25 | Moving |
| 3 | ElectricBoxConnecting | 26 | LongJogMoving |
| 4 | EmergencyStopHandling | 27 | RobotStopping |
| 5 | EmergencyStop | 28 | Disabling |
| 6 | Blackouting48V | 29 | RobotOpeningFreeDriver |
| 7 | Blackout48V | 30 | RobotClosingFreeDriver |
| 8 | Electrifying48V | 31 | FreeDriver |
| 9 | SafetyGuardErrorHandling | 32 | RobotHolding |
| 10 | SafetyGuardError | 33 | StandBy |
| 11 | SafetyGuardHandling | 34 | ScriptRunning |
| 12 | SafetyGuard | 35 | ScriptHoldHandling |
| 13 | ControllerDisconnecting | 36 | ScriptHolding |
| 14 | ControllerDisconnect | 37 | ScriptStopping |
| 15 | ControllerConnecting | 38 | ScriptStopped |
| 16 | ControllerVersionError | 39 | HRAppDisconnected |
| 17 | EtherCATError | 40 | HRAppError |
| 18 | ControllerChecking | 41 | RobotLoadIdentify |
| 19 | Reseting | 42 | Braking |
| 20 | RobotOutofSafeSpace | 43 | TemperatureTooLow |
| 21 | RobotCollisionStop | 44 | FTOpeningFreeDriver |
| 22 | Error | 45 | FTClosingFreeDriver |
| | | 46 | FTFreeDriver |

**Типичный happy-path**: `PreInitialize`(0) → `Initialize`(1) → `ElectricBoxDisconnect/Connecting`(2/3)
→ `Blackout48V`(7) → `Electrifying48V`(8) → `ControllerDisconnect/Connecting`(14/15)
→ `Disable`(24) → `Enabling`(23) → `StandBy`(33) → `Moving`(25) во время движения.
Любой из 4/5/9/10/20/21/22 — фолт, требует `HRIF_GrpReset` перед повторным enable.

### Внутренние классы транспорта (не часть публичного HRIF_* API)

| Класс.Метод | Назначение | Заметки |
|---|---|---|
| `RbtClient.Connect2CPS(hostName, nPort)` | Открывает TCP, стартует heartbeat, подключает fast-cmd порт | Вызывается из `HRIF_Connect`. Heartbeat пингует `IsSimulation` раз/сек; при отказе сам отключается — **не** переподключается автоматически. |
| `RbtClient.DisconnectFromCPS()` | Закрывает оба сокета, стопит heartbeat | Идемпотентен. |
| `PluginClient` (порт 40005) | Отдельный канал к "v8 plugin" серверу, если `IsHRAppCmdExist` прошёл при коннекте | Тот же протокол `cmd,OK/Fail,payload,;`. Не часть документированного HRIF_* API. |

### Внутренние wait-хелперы (осторожно!)

| Метод | Сигнатура | Поведение |
|---|---|---|
| `waitMoveDone` | `(boxID, rbtID)` | Блокирует до завершения движения через `HRIF_ReadRobotState`. **Игнорирует аргументы** — всегда опрашивает box 0/robot 0. |
| `waitBlendingDone` | `(boxID, rbtID)` | Аналогично, но по флагу блендинга. Тоже хардкод box 0/robot 0. |
| `waitFSM` | `(targetFSM, wait_timeout)` | Опрашивает `HRIF_ReadCurFSM(0,0,...)` каждые 0.1с до совпадения или таймаута; -1 если первое чтение пустое. |
| `_waitMotion` | internal | **ОПАСНО**: при ошибке/estop/disable вызывает `os._exit(0)` — убивает весь процесс Python, не исключение! Не использовать `waitMoveDone`/`waitBlendingDone` там, где нужна graceful-обработка ошибок — лучше свой poll-loop на `HRIF_ReadRobotState`. |

**`HRIF_ReadRobotState(boxID, rbtID, result)`** — ключевое чтение состояния (13 полей, 0/1 если не указано иначе):

| Idx | Поле | 0 | 1 |
|---|---|---|---|
| 0 | moving | нет | движется |
| 1 | enabled | выкл | включен |
| 2 | error | нет | есть ошибка |
| 3 | код ошибки | — | число |
| 4 | ось ошибки | 0–5 | |
| 5 | brake | заблокирован | **расблокирован (ось может упасть под гравитацией!)** |
| 6 | paused | нет | на паузе |
| 7 | emergency stop | нет | да |
| 8 | световой барьер | не сработал | сработал |
| 9 | электропитание (48В) | нет | есть |
| 10 | бокс подключен | нет | да |
| 11 | waypoint/blend завершён | в движении | завершено |
| 12 | факт.позиция достигнута | cmd≠act | достигнуто |

### Часть 1 — Инициализация/подключение

| Функция | Параметры | Возврат | Заметки |
|---|---|---|---|
| `HRIF_Connect(boxID, hostName, nPort)` | IP, порт (обычно **10003**) | nRet | Открывает сокет+heartbeat(+plugin). Исключение → **39504**. Вызывать первым. |
| `HRIF_DisConnect(boxID)` | — | nRet | Закрывает всё. |
| `HRIF_IsConnected(boxID)` | — | **bool напрямую** (не через result!) | Локальный флаг, не живой пинг. |
| `HRIF_ShutdownRobot(boxID)` | — | nRet | Полное выключение ОС контроллера. |
| `HRIF_Connect2Box(boxID)` | — | nRet | Контроллер↔электрошкаф. Нужен перед Electrify. |
| `HRIF_Electrify(boxID)` / `HRIF_BlackOut(boxID)` | — | nRet | Вкл/выкл 48В питания. |
| `HRIF_Connect2Controller(boxID)` | — | nRet | Старт EtherCAT master → состояние **Disable**. |
| `HRIF_SetSimulation(boxID, state)` | 0=реал,1=симуляция | nRet | **Только в состоянии BlackOut (выключенное питание)**, иначе ошибка **20018**. |
| `HRIF_IsSimulateRobot/IsControllerStarted(boxID, result)` | — | result[0]: 0/1 | |
| `HRIF_GetErrorCodeStr(boxID, nErrorCode, result)` | код | result[0]: текст ошибки | Расшифровка любого nRet. |
| `HRIF_ReadVersion` / `HRIF_ReadRobotModel` | — | строки версий/модели | |

### Часть 2 — Управление группой осей (Enable/Disable/Stop/FreeDrive/Brake)

| Функция | Заметки |
|---|---|
| `HRIF_GrpEnable/GrpDisable(boxID, rbtID)` | Пробуют новую команду `GrpPowerOn/Off`, при ошибке 20005 — fallback на legacy `GrpEnable/Disable`. |
| `HRIF_GrpReset(boxID, rbtID)` | Сброс фолта/ошибки перед повторным enable. |
| `HRIF_GrpStop` / `GrpInterrupt` / `GrpContinue` | Хард-стоп / пауза / продолжение. |
| `HRIF_GrpOpenFreeDriver` / `GrpCloseFreeDriver` | Режим "teach" (можно вручную двигать рукой). |
| `HRIF_OpenBrake(boxID, nAxisID)` / `CloseBrake` | `nAxisID` 0–5 (J1–J6). **Осторожно**: расблокировка тормоза без подпорки — ось падает под гравитацией. |
| `HRIF_ReadBrakeStatus(boxID, result)` | `result[1..6]` J1–J6 (индекс **с 1**, не с 0!), 0=released/1=applied. |
| `HRIF_MoveToSS(boxID)` | В предустановленную "safe space" позицию. |
| `HRIF_EnterSafeGuard(boxID, rbtID, flag)` | Софт-estop через световой барьер. Выход требует доп. действия оператора на пульте ("Light Curtain Recovery"), одного `flag=0` недостаточно. |
| `HRIF_MoveAlignToZ(boxID, rbtID, tcp, ucs, result)` | **Неблокирующий/инкрементальный** — опрашивать в цикле до `result[0]=='1'`. |
| `HRIF_LoadIdentify` / `HRIF_GetLoadIdentifyResult` | Авто-идентификация массы/центра масс груза; движение по тестовым траекториям. result[0]: 4=в процессе, опрашивать. |

### Часть 3 — Управление скриптами

`HRIF_StartScript/StopScript/PauseScript/ContinueScript(boxID)`, `HRIF_SwitchScript(boxID, rbtID, name)` (.json),
`HRIF_ReadDefaultScript(boxID, rbtID, result)`, `HRIF_RunFunc(boxID, funcName, params, result)` (вызов функции с пульта).
FSM-состояния `ScriptRunning`(34)/`ScriptHold*`(35/36)/`ScriptStop*`(37/38) можно опрашивать вместо парсинга result.

### Часть 4 — IO управляющего бокса (Box CI/DI/CO/DO/AI/AO + концевой IO)

Все битовые значения — строки "0"/"1".

| Функция | Диапазон bit | Заметки |
|---|---|---|
| `HRIF_ReadBoxCI/DI/CO/DO(boxID, bit, result)` | 0–7 | result[0]: 0/1 |
| `HRIF_ReadAllBoxCI/DI/CO/DO(boxID, result)` | — (все 8) | **Подозрение на баг**: команда строится как `ReadBoxXX,0,1,...,7,;` — похоже на передачу 8 битовых индексов туда, где одно-битовый вариант ждёт один аргумент. Плюс безусловный debug `print(command)`. **Проверить эмпирически на реальном контроллере** до использования; как fallback — цикл по `ReadBoxXX(bit)` для bit 0–7. |
| `HRIF_ReadBoxAI(boxID, bit, result)` | bit 0/1 (2 канала) | result[0]: значение, режим (4-20мА или 0-10В) фиксирован аппаратно |
| `HRIF_ReadBoxAO(boxID, bit, result)` | bit 0/1 | result[0]=режим(0=V,1=A), result[1]=значение |
| `HRIF_SetBoxCO/SetBoxDO(boxID, bit, state)` | bit 0–7 | state 0/1 |
| `HRIF_SetBoxAOMode(boxID, index, pattern)` | index 0/1 | pattern 1=voltage,2=current — **нумерация 1/2 отличается от Read (0/1), сверить с прошивкой** |
| `HRIF_SetBoxAOVal(boxID, index, value, pattern)` | value 0–20 | 4-20мА или 0-10В по режиму |
| `HRIF_SetEndDO(boxID, rbtID, bit, state)` | bit 0–3 (только 4 бита!) | концевой (инструментальный) DO |
| `HRIF_ReadEndDI/ReadEndDO(boxID, rbtID, bit, result)` | bit 0–2 | концевой DI/DO readback |
| `HRIF_SetMoveParamsAO(boxID, nState, nIndex, dInitAO, dWeldingAO)` | — | По мануалу специфично для **сварочного** AO (вряд ли нужно для покраски/штукатурки) |

### Гочи для будущего `modules/elfin/`

1. `os._exit(0)` внутри `_waitMotion` (используется `waitMoveDone`/`waitBlendingDone`) **убивает весь процесс** при ошибке/estop — не перехватывается. Так как в том же процессе может жить и ferret-пайплайн (этап 3 roadmap "снимок + перемещение"), для модуля Elfin нужен собственный poll-loop поверх `HRIF_ReadRobotState`, который райзит исключение, а не валит процесс.
2. Порядок bring-up: `HRIF_Connect` → `HRIF_Connect2Box` → `HRIF_Electrify` → `HRIF_Connect2Controller` → (`HRIF_SetSimulation` только пока выключен) → `HRIF_GrpEnable` → готов к движению. Проверять переходы через `waitFSM`, не через `sleep()`.
3. `HRIF_SetSimulation` падает с 20018 если робот не в BlackOut.
4. `ReadAllBox{CI,DI,CO,DO}` — подозрение на баг построения команды, проверить перед тем как закладываться в модуль.

---

## 2. IO, Motion Limits, Payload & Status Reads

*Источник: CPS.py строки 1070–2270.*

### Конвенции

- Единицы: углы `°`, линейные `mm`, линейная скорость `mm/s`, линейное ускорение `mm/s²`,
  угловая скорость джойнтов `°/s`, угловое ускорение `°/s²`, ток `A`.
- **`_nJ`-варианты**: обобщение на N осей (не только 6) — та же семантика, массивы длины `n`
  вместо фиксированных 6; смещения в `result` сдвигаются соответственно. Не документируются
  отдельно, см. базовую функцию.

### Концевой IO (End-effector)

| Функция | Params | Returns | Заметки |
|---|---|---|---|
| `HRIF_ReadEndDI(boxID, rbtID, bit, result)` | bit | result[0]: 0/1 | wire-команда `ReadEI` |
| `HRIF_ReadEndDO(boxID, rbtID, bit, result)` | bit | result[0]: 0/1 | wire-команда `ReadEO` |
| `HRIF_ReadEndAI(boxID, rbtID, bit, result)` | bit 0/1 | result[0]: значение | 4-20мА или 0-10В, режим фикс. по каналу |
| `HRIF_ReadEndBTN(boxID, rbtID, result)` | — | result[0..3]: кнопки 1-4 | зависит от установленного инструмента |
| `HRIF_EnableEndBTN(boxID, rbtID, state)` | state 0/1 | nRet | |
| `HRIF_SetEndDO(boxID, rbtID, bit, state)` | bit, state | nRet | запись концевого DO (счётчик к Read выше) |

### Комбинированная установка IO за один вызов

| Функция | Назначение | Заметки |
|---|---|---|
| `HRIF_cdsSetIO(boxID, rbtID, nEndDOMask, nEndDOVal, nBoxDOMask, nBoxDOVal, nBoxCOMask, nBoxCOVal, nBoxAOCH0_Mask, nBoxAOCH0_Mode, nBoxAOCH1_Mask, nBoxAOCH1_Mode, dbBoxAOCH0_Val, dbBoxAOCH1_Val)` | Атомарно задаёт несколько выходов сразу | `*Mask` — 8-битные маски (бит=1 → применить соотв. значение). AO mode: 1=voltage, 2=current. Значение 0–20. |
| `HRIF_SetIOBeforeTarget(boxID, rbtID, ..., nMode, nRemainTimeOrDist)` | Те же параметры, но IO срабатывает **заранее**, за N времени/расстояния до конца MoveJ/L/C | `nMode`: 0=по времени (мс, 1-5000), 1=по дистанции (мм, 1-1000). Если робот не движется — применяется сразу. Неблокирующий. |

### Override, Tool Motion, Payload

| Функция | Назначение | Диапазон/заметки |
|---|---|---|
| `HRIF_SetOverride(boxID, rbtID, vel)` / `ReadOverride` | Глобальный множитель скорости | **0.01–1.00** |
| `HRIF_SetToolMotion(boxID, rbtID, state)` | Режим движения в системе координат инструмента | state 0/1, влияет на интерпретацию jog/motion |
| `HRIF_SetPayload(boxID, rbtID, Mass, Center_X, Center_Y, Center_Z)` | Текущая полезная нагрузка | Mass [кг], Center [мм]. Важно для точной компенсации момента/force control |
| `HRIF_ReadPayload(boxID, result)` | result[0]=Mass, [1..3]=CoM | **нет rbtID** — это box-level вызов |
| `HRIF_ReadMaxPayload(boxID, result)` | result[0]=кг макс | нет rbtID |

### Лимиты скорости/ускорения — Set

| Функция | Диапазон | Заметки |
|---|---|---|
| `HRIF_SetJointMaxVel(boxID, rbtID, Joint[6])` | 0–200 °/s (модельно) | `_nJ` вариант |
| `HRIF_SetJointMaxAcc(boxID, rbtID, Joint[6])` | 0–720 °/s² | ускорение должно "превышать" скорость по формулировке мануала — трактовать как "достаточно для достижения лимита скорости" |
| `HRIF_SetLinearMaxVel(boxID, rbtID, MaxVel)` | 0–3000 мм/с, default 500 | |
| `HRIF_SetLinearMaxAcc(boxID, rbtID, MaxAcc)` | 0–2500 мм/с², default 2500 | |

### Лимиты диапазона (ACS=joint, PCS=Cartesian)

| Функция | Заметки |
|---|---|
| `HRIF_SetMaxAcsRange(boxID, rbtID, pMax, pMin)` | per-joint углы, пример `±360/±135/±153/±360/±180/±360` |
| `HRIF_SetMaxPcsRange(boxID, rbtID, pMax, pMin, pUcs)` | **Баг реализации в питон-обёртке**: Rx/Ry/Rz хардкодятся в ±180° независимо от того, что передал вызывающий — честно работают только XYZ |
| `HRIF_ReadMaxRange(boxID, rbtID, result)` | [0:6] макс.угол, [6:12] мин.угол, [12:18] макс XYZRxRyRz, [18:24] мин |
| `HRIF_SetCollideLevel(boxID, nSafeLevel)` | 0–5. **Противоречие в документации**: docstring в CPS.py говорит 0=макс.чувствительность, PDF говорит 0=низкий риск — направление требует эмпирической проверки на реальном железе |

### Статус/ошибки/позиции — Reads

Ключевые: `HRIF_ReadEmergencyInfo(boxID, result)` — двухканальная диагностика E-stop/светового барьера
(result[0]=несовпадение цепей E-stop, [1]=E-stop активен, [2]=несовпадение цепей барьера, [3]=барьер сработал;
E-stop обрезает питание, барьер — только стопает движение, питание остаётся).

`HRIF_ReadCurWaypointID`, `HRIF_ReadAxisErrorCode` (result[0]=общий код, [1:7]=по осям J1-J6),
`HRIF_ReadPointByName(boxID, rbtID, pointName, result)` — полная поза сохранённой точки:
[0:6] углы, [6:12] Cartesian XYZ/RxRyRz, [12:18] TCP-relative, [18:24] UCS-relative.
`HRIF_ReadPointList` — список всех сохранённых точек.

**FSM-чтения**: `HRIF_ReadCurFSM` (result[0]=код, [1]=описание), `HRIF_ReadCurFSMFromCPS` (только код, легче).
Полная таблица кодов FSM — см. раздел 1 выше (`RbtFSM`).

**`HRIF_ReadRobotState`** — см. таблицу 13 полей в разделе 1. **`HRIF_ReadRobotFlags`** — облегчённая версия,
только первые 8 полей (без E-stop/барьера/питания/подключения/факт.позиции).

### Чтения позиции/скорости/тока — сводная таблица

`Cmd*` = командное (целевое), `Act*` = фактическое (измеренное). Все — read-only, блокирующие.

| Функция | Returns | Units |
|---|---|---|
| `HRIF_ReadActPos` | [0:6] углы, [6:12] Cartesian XYZ/RxRyRz, [12:18] TCP-rel, [18:24] UCS-rel | °/мм+° |
| `HRIF_ReadCmdJointPos` | [0:6] углы, [6:12] Cartesian | °/мм+° |
| `HRIF_ReadActJointPos` | [0:6] только углы | ° |
| `HRIF_ReadCmdTcpPos` / `ReadActTcpPos` | [0:6] TCP XYZ/RxRyRz | мм+° (нет `_nJ` — TCP всегда 6-DOF) |
| `HRIF_ReadCmdJointVel` / `ReadActJointVel` | [0:6] скорости осей | °/с |
| `HRIF_ReadCmdTcpVel` / `ReadActTcpVel` | [0:6] XYZ-скорость + угловая | мм/с + °/с |
| `HRIF_ReadCmdJointCur` / `ReadActJointCur` | [0:6] токи моторов | A |
| `HRIF_ReadTcpVelocity` | result[0]=командная скаляр.скорость, [1]=фактическая | мм/с (скаляр, не вектор!) |

**Частые путаницы**: `ReadActPos` (24 значения, с TCP/UCS-relative) vs `ReadActJointPos` (6 значений, только джойнты).
`Read*TcpVel` (полный вектор 6-DOF) vs `ReadTcpVelocity` (2 скаляра: команда+факт) — разная форма несмотря на похожие имена.

### Известные пробелы в документации (на заметку)

- Полная таблица кодов FSM не найдена целиком в PDF-выдержке (восстановлены коды 14/24/33 из примера кода) —
  полный список восстановлен выше из `RbtFSM` enum в CPS.py, это надёжный источник.
- `HRIF_SetCollideLevel` — направление чувствительности противоречиво (см. выше).
- `HRIF_SetMaxPcsRange` — баг обёртки, игнорирует вращательные лимиты.

---

## 3. Kinematics, Coordinates (TCP/UCS) & Force Control

*Источник: CPS.py строки ~2270–4600 (части 7–9: calculation, TCP/UCS, force control interfaces).*

### Конвенции (из кода)

- **Формат позы**: везде `[X, Y, Z, RX, RY, RZ]` — позиция в **мм**, ориентация как **Euler углы в градусах**,
  fixed/extrinsic XYZ порядок (RPY вокруг осей базовой системы, стандарт для Elfin/CPS).
- **Порядок кватерниона**: `HRIF_Quaternion2RPY(boxID, dQuaW, dQuaX, dQuaY, dQuaZ, result)` — **W,X,Y,Z** (scalar-first, не X,Y,Z,W!). `HRIF_RPY2Quaternion` возвращает в том же порядке W,X,Y,Z.
- **Joint positions (ACS)**: градусы, по значению на ось (6, либо `_nJ` для другого числа осей).
- **Фреймы**: `Base` = базовая система робота; `UCS` (User CS) = рабочая система, заданная относительно Base;
  `TCP` (Tool Center Point) = система инструмента относительно фланца. Декартова поза осмысленна только вместе
  с явной парой `(TCP, UCS)`.
- Скорости: линейная мм/с, угловая °/с. Сила/момент: Н, Н·м.
- *(Правило правой руки стандартно для этого класса промышленных рук — не было возможности перепроверить по PDF,
  poppler не был доступен агенту; проверить по главе кинематики мануала перед тем, как закладываться на знак
  угла в чувствительных к force-control задачах.)*

### Кватернион ↔ Euler

```python
HRIF_Quaternion2RPY(boxID, dQuaW, dQuaX, dQuaY, dQuaZ, result)  # result[0..2] = RX,RY,RZ (deg)
HRIF_RPY2Quaternion(boxID, Rx, Ry, Rz, result)                  # result[0..3] = W,X,Y,Z
```
Оба игнорируют `rbtID` (хардкод 0) — чистая математика, не привязана к состоянию робота.
Полезно для конвертации ориентаций, полученных из сканирования (нормали плоскостей из Open3D/ferret-пайплайна),
в формат RPY, который ожидает остальной API.

### Forward / Inverse Kinematics

```python
HRIF_GetInverseKin(boxID, rbtID, rawPCS, rawACS, tcp, ucs, result)
# rawPCS: целевая поза [X,Y,Z,RX,RY,RZ] в заданных (tcp,ucs)
# rawACS: референсные/seed-углы (deg) — выбор ветки IK среди до 8 решений (локоть/запястье)
#         для 6-осевой руки. Плохой seed → валидное, но неожиданное решение.
# result[0..5]: решение J1..J6 (deg)

HRIF_GetForwardKin(boxID, rbtID, rawACS, tcp, ucs, result)
# rawACS (deg) -> result[0..5]: поза в заданных (tcp,ucs)
```
`_nJ`-варианты обобщают число осей. Это **чистые калькуляторы** — не двигают робота, не зависят от текущего
состояния контроллера (кроме валидного `rbtID`). Хорошо для offline-проверки: достижима ли целевая поза
со скана до отправки команды движения, либо обратного восстановления TCP-позы по снэпшоту углов.

### Base ↔ UCS/TCP трансформации

```python
HRIF_Base2UcsTcp(boxID, Base, TCP, UCS, result)   # поза в Base -> поза в (UCS,TCP)
HRIF_UcsTcp2Base(boxID, UcsTcp, TCP, UCS, result) # обратное направление
```
Оба игнорируют `rbtID` — чистая math. Прямой инструмент для "есть поза стены из скана в одном фрейме,
нужна эквивалентная в Base" и обратно.

### Алгебра поз (`Pose*`)

Работают с сырыми `[X,Y,Z,RX,RY,RZ]`, без привязки к `rbtID`:

| Функция | Сигнатура | Смысл |
|---|---|---|
| `HRIF_PoseAdd` | `(boxID, pos1, pos2, result)` | Композиция двух поз (pos2 применяется во фрейме pos1) |
| `HRIF_PoseSub` | `(boxID, pos1, pos2, result)` | Обратное к PoseAdd — относительная поза pos2→pos1 |
| `HRIF_PoseTrans` | `(boxID, pos1, pos2, result)` | pos2 (задана в UCS=pos1, который сам в Base) → полностью в Base |
| `HRIF_PoseInverse` | `(boxID, pos1, result)` | Инверсия одной позы (A→B становится B→A) |
| `HRIF_PoseDist` | `(boxID, pos1, pos2, result)` | result[0]=евклидово расстояние (мм), [1]=угол между ориентациями. Код сначала пробует `CalPointDistance`, при ошибке 20005 — fallback на `PoseDist` (разница команд между версиями прошивки) |
| `HRIF_PoseInterpolate` | `(boxID, pos1, pos2, alpha, result)` | Линейная интерполяция (alpha: 0=pos1, 1=pos2) — промежуточные точки вдоль пути скана стены |
| `HRIF_PoseDefdFrame` | `(boxID, pos1..pos6, result)` | 6-точечный решатель центра вращения: 3 точки до + 3 после поворота → UCS, описывающая центр/ось поворота |

### Калибровка плоскости/линии/TCP

```python
HRIF_CalUcsPlane(boxID, pos1, pos2, pos3, result)
# 3 точки (только позиция) -> result[0..5]: UCS-поза плоскости через эти точки.
# ПРЯМО РЕЛЕВАНТНО roadmap-этапу 3 ("RANSAC-плоскость → отклонение → корректирующее
# движение"): получив 3 точки (или подогнанную плоскость) со скана стены, эта функция
# даёт robot-side UCS, выровненную по плоскости стены.

HRIF_CalUcsLine(boxID, pos1, pos2, result)      # UCS по линии через 2 полные позы
HRIF_CalTcp3P(boxID, pos1, pos2, pos3, result)  # 3-точечная калибровка TCP (pivot calibration)
# result[0:3]=смещение TCP, [3:6]=ориентация (обычно 0), [6]=качество (0 хорошо/1 плохо/2 аномалия)

HRIF_CalTcp4P(boxID, pos1..pos4, result)
# 4-точечный вариант: тот же result[0:7] + result[7:11] = валидность каждой из 4 точек

HRIF_CalTCPOrt(boxID, rbtID, dUcs, dPcs, result)
# Ориентация TCP (result[0:3]=RX,RY,RZ), нужная для реализации заданной PCS-позы в заданной UCS.
```

### Инверсная динамика

```python
HRIF_GetInverseDynamics(boxID, pose, vel, acc, result)
# pose/vel/acc: позиция(deg)/скорость/ускорение по осям (6 значений)
# result[0..5]: требуемые моменты (Н·м). rbtID не используется (хардкод 0).
```
Не нужно сейчас для позиционирования покраски/штукатурки, но пригодится позже для проверки
лимитов момента при добавлении инструмента/нагрузки на концевик.

### Настройка и выбор TCP/UCS

```python
HRIF_SetTCP(boxID, rbtID, TCP)  / HRIF_SetUCS(boxID, rbtID, UCS)          # ad hoc, сырой массив[6]
HRIF_ReadCurTCP / ReadCurUCS(boxID, rbtID, result)                        # текущая поза

HRIF_SetTCPByName / SetUCSByName(boxID, rbtID, Name)                      # выбор именованного фрейма
HRIF_ReadTCPByName / ReadUCSByName(boxID, rbtID, Name, result)            # поза по имени

HRIF_ConfigTCP(boxID, name, pos) / ConfigUCS(boxID, name, pos)            # создать/перезаписать именованный фрейм (rbtID НЕ параметр — хардкод 0)
HRIF_ReadTCPList / ReadUCSList(boxID, rbtID, result)                      # список всех имён

HRIF_SetDftTCP(boxID, rbtID, TCP)                                         # назначить "дефолтный" именованный TCP
```
Два пути задать фрейм: сырая поза напрямую (`SetTCP`/`SetUCS`, для одноразового использования) или
персистентный именованный фрейм (`ConfigTCP`/`ConfigUCS` + выбор по имени). Для скан-driven workflow
естественнее ad hoc путь: посчитать UCS по плоскости стены через `HRIF_CalUcsPlane`, затем `HRIF_SetUCS`
напрямую с результатом.

### Угол монтажа базы

```python
HRIF_SetBaseInstallingAngle(boxID, rbtID, rotation, tilt)
HRIF_GetBaseInstallingAngle(boxID, rbtID, result)  # result[0]=rotation, [1]=tilt
```
Компенсирует установку руки под углом/наклоном относительно гравитационной вертикали (например, на
наклонной тележке) — влияет на компенсацию гравитации/динамику и force control, не на чистую кинематику.
Актуально, когда манипулятор Rawshan встанет на мобильную базу, которая не идеально горизонтальна.

### Комбинированные чтения координат

```python
HRIF_ReadActCoord(boxID, rbtID, TCP, UCS, result)
# TCP, UCS: ИМЕНА (строки) предустановленных фреймов (не сырые массивы!)
# result[0..5]: текущие углы; result[6..11]: текущая поза в этих (TCP,UCS)
```
Удобное чтение: при явных именах фреймов — оба представления за один round-trip
(вместо отдельных `ReadActJointPos` + `ReadActPos` + ручной трансформации).

### Force Control — компактно (низкий приоритет для текущего этапа)

Force control не нужен сейчас для позиционирования покраски/штукатурки (это не контактная отделка
с регулируемым усилием), поэтому — только сжатые таблицы.

**Состояние/жизненный цикл**: `HRIF_SetForceControlState(state)` (0=закрыт/1=открыт), `ReadForceControlState`
(result[0]: 0 закрыт/1 seeking/2 seeking завершён/3 free drive), `ForceControlInterrupt/Continue`, `SetForceZero`
(обнулить/тарировать датчик). `HRIF_SetScriptForceControlState(...)` — комбо "настроить всё и включить/выключить",
внутри сама блокирующе опрашивает состояние до стабилизации.

**Стратегия/цели**: `SetForceToolCoordinateMotion` (датчик выровнен с TCP или нет), `SetForceControlStrategy`
(0=compliant/1=constant force), `SetControlFreedom(freedom[6])` (маска по DOF: force- vs position-控ролируемые
оси), `SetForceControlGoal`/`SetControlGoal` (целевые сила/момент по DOF), `SetMaxSearchVelocities`/
`SetMaxSearchDistance` (лимиты скорости/дистанции при поиске контакта), `SetForceDataLimit`/`SetForceDistanceLimit`.

**PID/динамика**: `SetPIDControlParams(fP,fI,fD,tP,tI,tD)`, `SetMassParams`/`SetDampParams`/`SetStiffParams`
(виртуальные масса/демпфирование/жёсткость по DOF — admittance/impedance модель), `SetSteadyContactDeviationRange`,
`SetDepthThresholdForDampingArea`, `SetFTMovingAvgFilterParams`.

**Free-drive (ручное ведение) через force sensing**: `SetForceFreeDriveMode`, `SetFreeDrivePositionAndOrientation`,
`SetFreeDriveMotionFreedom`/`ReadFTMotionFreedom`, `SetFTFreeFactor`, `SetFTFreeDriveSpeedMode`/`ReadFTFreeDriveSpeedMode`
(0 normal/1 slow/2 fast/3 welding), `SetMaxFreeDriveVel`, `SetTangentForceBounds`, `SetFreeDriveCompensateForce`,
`SetFTWrenchThresholds` (deadband активации).

**Safe planes**: `AddSafePlane`/`UpdateSafePlane`/`DelSafePlane`/`ReadSafePlaneList`/`ReadSafePlane` — виртуальные
плоскости безопасности, привязанные к именованной UCS.

**Калибровка датчика**: `SetInitializeForceSensor` (тара силы/момента, вес инструмента, CoM, угол монтажа),
`GetLastCalibParams`, `SetFTCalibration`, `ReadFTData`/`ReadForceData` (result[0:6]=Fx,Fy,Fz,Mx,My,Mz),
`ReadFTCabData`, `SetFTUCS`/`ReadFTUCS`.

**На будущее**: admittance-параметры (Mass/Damp/Stiff) говорят, что контроллер реализует impedance control —
закладывать это в бюджет, если/когда появится инструмент с контактным усилием (шпаклевание/шлифовка),
это явно позже этапа "снимок + перемещение" в roadmap.

---

## 4. Motion Commands (Jog, WayPoint, MoveJ/L/C/Z/E/S)

*Источник: CPS.py строки 4596–5725; PDF §3.10 "General Motion Control Commands", стр. 244–318.*

**Это самый важный раздел для проекта** — именно сюда попадают команды "переместиться в позу,
вычисленную по данным скана".

### Общая модель

Все команды движения (кроме jog/relative) идут через два протокола:
- `WayPoint,...` — используют `HRIF_WayPoint`, `HRIF_WayPointEx`, а также `MoveJ`/`MoveL` (это тонкие обёртки,
  хардкодящие поле `type`).
- Отдельные команды: `MoveC`, `MoveZ`, `MoveE`, `MoveS`, `MoveRelJ`, `MoveRelL`, `WayPointRel`, `WayPoint2`.

**Формат точки**: каждый 6-элементный массив позы (`points`, `EndPos`, `StartPoint`, `dP1`...) — это
`[X, Y, Z, Rx, Ry, Rz]`, X/Y/Z в **мм**, Rx/Ry/Rz в **градусах** (Euler, не кватернион). Массивы углов
(`RawACSpoints`, `AcsPos`) — `[J1..J6]` в **градусах**. `_nJ`-варианты — для роботов с другим числом осей.

**Флаг `isJoint`/`isUseJoint`** (когда `type`/`nMoveType == 0`, joint-режим):
- `isJoint = 0`: реальная цель — `points` (Cartesian), решается через IK; `RawACSpoints` — только
  seed/референс для выбора ветки IK (локоть вверх/вниз и т.п.).
- `isJoint = 1`: реальная цель — `RawACSpoints` напрямую; `points`/`tcp`/`ucs` игнорируются.
- При `type/nMoveType == 1` (чисто линейное движение, напр. `HRIF_MoveL`) `isJoint` не применяется —
  `points` всегда цель, `RawACSpoints` — только seed (рекомендуется передавать углы близко к ожидаемой целевой позе).

**`tcp`/`ucs`**: либо **строка-имя** (`"TCP"`, `"Base"` — всегда валидные дефолты) для `WayPoint`/`MoveJ`/`MoveL`/
`MoveC`, либо **явный массив[6]** `[X,Y,Z,Rx,Ry,Rz]` для `*Ex`-вариантов (`WayPointEx`) — когда фрейм вычисляется
на лету (например, из данных скана), а не берётся с пульта.

**`radius` (блендинг)**: радиус скругления угла в точке (мм) — вместо полной остановки на точке контроллер
плавно "срезает" угол этим радиусом. `radius = 0` = полная остановка в точке (нужно перед IO-триггером,
например срабатыванием дозатора краски). `HRIF_WayPoint2` поддерживает line→line **и** line→arc блендинг
без остановки; обычный `WayPoint` — только line→line.

**`speed`/`acc` vs глобальные лимиты**: это лимиты **на конкретный вызов**, не глобальное состояние — они
взаимодействуют с (и ограничиваются) `HRIF_SetJointMaxVel/Acc`, `HRIF_SetLinearMaxVel/Acc` (раздел 2) и
масштабируются через `HRIF_SetOverride`. Мануал многократно отмечает, что "ускорение должно быть больше
скорости" — похоже на артефакт документации, а не реальное физическое ограничение, но лучше придерживаться
(например типичные демо-значения `speed=50, acc=50`).

**`isSeek`/`bit`/`state` (останов по DI)**: `isSeek=1` взводит наблюдение за цифровым входом бокса `bit`
(0–7) во время движения — если DI читает `state` (0/1), робот **останавливается досрочно** (например,
"двигаться к стене до срабатывания датчика касания"). При `isSeek=0` — `bit`/`state` игнорируются, едет до конца.

**`cmdID`**: строковый идентификатор waypoint-а, для последующего трекинга (напр. через `HRIF_ReadCurWaypointID`).

### Асинхронность и определение завершения

Команды движения **неблокирующие**: `nRet=0` значит "команда принята в очередь", не "робот доехал".
Чтобы узнать, что физическое движение завершено:

- **`HRIF_IsMotionDone(boxID, rbtID, result)`** — `result[0]==True`, когда робот полностью остановился
  (включая завершение любого блендинга). Общая проверка "весь маршрут завершён". Типичный паттерн:
  ```python
  result = []
  while True:
      cps.HRIF_IsMotionDone(0, 0, result)
      if result[0]:
          break
      time.sleep(0.05)
  ```
- **`HRIF_IsBlendingDone(boxID, rbtID, result)`** — уже, проверяет только блендинг **текущей точки**
  (можно ли считать эту точку "пройденной" и ставить в очередь следующую). **Явная оговорка мануала**:
  это НЕ означает, что робот полностью остановился — например под force control/pose-tracking может
  вернуть True, пока робот продолжает двигаться (просто нет следующей точки в очереди).

**Практическое правило для Rawshan** (движение к позе, вычисленной из скана): отправить `HRIF_MoveL(...)`,
затем опрашивать `HRIF_IsMotionDone` в цикле до `True`, прежде чем читать данные сенсоров или слать
следующую команду движения.

### Ключевые функции waypoint/линия/джойнт

#### `HRIF_WayPoint(boxID, rbtID, type, points, RawACSpoints, tcp, ucs, speed, Acc, radius, isJoint, isSeek, bit, state, cmdID)`
Базовая универсальная точка; на ней построены `MoveJ`/`MoveL`.
- `type`: 0 = joint-space (как MoveJ), 1 = linear/Cartesian (как MoveL)
- остальные параметры — см. общую модель выше

```python
Point = [0,0,0,0,0,0]           # неважно, т.к. isJoint=1
rawACS = [0,0,90,0,90,0]
nRet = cps.HRIF_WayPoint(0, 0, 0, Point, rawACS, "TCP", "Base", 50, 50, 50, 1, 0, 0, 0, "0")
```
`HRIF_WayPoint_nJ` — вариант переменной длины joint-массива.

#### `HRIF_WayPointEx(...)`
То же, но **`tcp` и `ucs` — явные массивы[6]**, а не строки-имена; порядок аргументов отличается
(`...points, RawACSpoints, Tcp, Ucs, speed, acc, radius, isJoint,...` — внимание, `ucs` перед `tcp` по
позиции отличается от `WayPoint`, сверяться с реальной сигнатурой при использовании).
`HRIF_WayPointEx_nJ` — вариант переменной длины joint-массива.

#### `HRIF_WayPoint2(boxID, rbtID, type, EndPos, AuxPos, AcsPos, Tcp, Ucs, Vel, Acc, Radius, isJoint, isSeek, bit, state, cmdID)`
Расширенная точка с поддержкой **дуг**: `type`: 0=joint, 1=linear, **2=arc** (новое по сравнению с WayPoint).
При `type=2`: `EndPos`=конец дуги, `AuxPos`=промежуточная/опорная точка дуги. Блендинг line→line и line→arc
без остановки (обычный `WayPoint` — только line→line). `HRIF_WayPoint2_nJ` — вариант переменной длины joint.

#### `HRIF_MoveJ(...)` / `HRIF_MoveL(...)`
`MoveJ` = `WayPoint` с хардкодом `type='0'`. `MoveL` = `WayPoint` с хардкодом `type='1'`, `isJoint='0'`
(параметр `isJoint` не экспонируется — линейное движение всегда целится в Cartesian `points`,
`RawACSpoints` — только seed для IK). **Мануал прямо рекомендует использовать `WayPoint` вместо этих
функций** для нового кода — они просто удобные обёртки. `_nJ`-варианты есть для обоих.

```python
Point = [420,0,445,180,0,180]
RawACSpoints = [0,0,90,0,90,0]
nRet = cps.HRIF_MoveL(0, 0, Point, RawACSpoints, "TCP", "Base", 50, 50, 50, 0, 0, 0, "0")
```

#### `HRIF_MoveC(boxID, rbtID, StartPoint, AuxPoint, EndPoint, fixedPosure, nMoveCType, nRadLen, speed, Acc, radius, tcp, ucs, cmdID)`
Круговое/дуговое движение через 3 точки.
- `fixedPosure`: 0=фиксированная ориентация, 1=переменная/плавная
- `nMoveCType`: **0=полная окружность, 1=дуга** (PDF — авторитетный источник; инлайн-docstring в CPS.py
  может перечислять в обратном порядке — проверять по PDF)
- `nRadLen`: при дуге — не используется; при полной окружности — число оборотов (дробная часть игнорируется)

При полном круге `EndPoint` — просто "точка на окружности", движение завершается после заданного числа оборотов.
`HRIF_MoveC_nJ` добавляет `joint` (референсные углы доп.осей) и `IsUseCurRefAC`.

### Специальные формы пути

#### `HRIF_MoveZ(...)` — зигзаг/растровый путь
Строит зигзаг между `StartPoint` и `EndPoint` по плоскости — **прямо релевантно для покраски/штукатурки**
(растровый обход участка стены). Параметры: `PlanePoint` (рабочая плоскость, либо текущая UCS-плоскость если
`EnablePlane=0`), `WIdth` (ширина зигзага), `Density` (шаг между линиями, либо авто от скорости),
`PosiTime`/`NegaTime` (задержка на разворотах — для дозирования/выдержки материала в точках разворота), `Radius`.

#### `HRIF_MoveE(...)` — эллиптическая дуга через 5 точек
`dP1..dP5` — 5 последовательных поз. **Явно указано в мануале как удалённая/неподдерживаемая на
контроллерах HR6.5+** — проверить версию прошивки перед использованием. Семантика `nOrientMode`/`nMoveType`
противоречива между inline-комментарием CPS.py и таблицей параметров PDF — проверять эмпирически.

#### `HRIF_MoveS(boxID, rbtID, dSpiralIncrement, dSpiralDiameter, dVelocity, dAcc, dRadius, sTcpName, sUcsName, cmdID)`
Архимедова спираль, старт с фиксированного радиуса 1мм. `dSpiralIncrement` (приращение радиуса за оборот, мм, >0),
`dSpiralDiameter` (конечный радиус, мм, >1). Потенциально полезно для спирального заполнения/затирки локального
дефекта (дырки) на стене.

### Относительные движения

- `HRIF_MoveRelJ(boxID, rbtID, nAxis, nDirection, dDistance)` — относительное движение одной оси (J1-J6), градусы.
- `HRIF_MoveRelL(boxID, rbtID, nAxis, nDirection, dDistance, nToolMotion)` — относительное по одной Cartesian оси;
  `nToolMotion`: 0=относительно UCS, 1=относительно TCP (важно для инкрементального отвода "назад по оси
  инструмента" после касания стены).
- `HRIF_WayPointRel(boxID, rbtID, nType, nPointList, Pos, rawACT, nrelMoveType, nAxisMask, dTarget, sTcpName, sUcsName, dVelocity, dAcc, dRadius, nIsUseJoint, nIsSeek, nIOBit, nIOState, strcmdID)` —
  общий относительный маршрут, multi-axis. `nAxisMask[6]` выбирает какие оси двигать, `dTarget[6]` — дистанции,
  `nrelMoveType`: 0=абсолютное значение, 1=накопительное (наложение на текущую позицию).
  `HRIF_WayPointRel_nJ` — вариант переменной длины joint.

### Jog-функции (краткая таблица)

| Функция | Поведение |
|---|---|
| `HRIF_ShortJogJ(boxID, rbtID, axisId, direction)` | Один дискретный шаг джойнта: **фикс. 2°, скорость ≤10°/с** |
| `HRIF_ShortJogL(boxID, rbtID, pcsId, direction)` | Один шаг Cartesian: **фикс. 2мм, ≤50мм/с** |
| `HRIF_LongJogJ(boxID, rbtID, axisId, direction, state)` | Старт/стоп непрерывного jog джойнта (≤10°/с). `state`: 0=стоп,1=старт |
| `HRIF_LongJogL(boxID, rbtID, pcsId, direction, state)` | Старт/стоп непрерывного Cartesian jog (≤30мм/с) |
| `HRIF_LongMoveEvent(boxID, rbtID)` | **Keep-alive для long jog** — вызывать каждые <200-500мс, иначе jog автостопится |

Jog **не** часть системы очереди WayPoint/Move — для ручного позиционирования/калибровки, не для
программных путей по данным скана.

### Практические заметки для будущего `modules/elfin/`

- Для "движение в позу, вычисленную из скана" — `HRIF_MoveL` или `HRIF_WayPoint(type=1)`, с `RawACSpoints`
  seed'нутым последней известной позой джойнтов (помогает IK выбрать ожидаемую ветку, избежать "перескока" конфигурации рядом с особыми точками).
- Всегда после команды движения — опрос `HRIF_IsMotionDone` перед следующим действием.
- `radius=0` там, где важна точность прибытия (перед IO-триггером инструмента); ненулевой `radius` для
  плавных растровых проходов (`HRIF_MoveZ` — готовый растровый паттерн покрытия стены).
- `isSeek`/`bit`/`state` можно переиспользовать для движений с детекцией контакта (не только "сварка/поиск").

---

## 5. Path/Trajectory Playback, Servo Streaming, Pose Tracking & Misc

*Источник: CPS.py строки ~5703–6886 (части 11–15); PDF §3.11–3.15 + Приложение 4.1.*

### 1. Path/Trajectory playback — три параллельные системы, выбрать одну

SDK предлагает три способа построить+воспроизвести траекторию. **Не смешивать вызовы между ними**
для одной траектории.

**Family A — legacy ACS-only (joint) путь** (`StartPushMovePathJ`):
```
HRIF_StartPushMovePathJ(trackName, speedRatio, radius)    # → "Teaching"
HRIF_PushMovePathJ(trackName, paramsJ)  × N (N > 4)       # → "Teaching in progress"
HRIF_EndPushMovePathJ(trackName)                           # → "Calculating" → авто "Calculation complete"
HRIF_ReadMovePathJState(trackName, result)                 # опрос result[0] до == 3
HRIF_MovePathJ(trackName)                                   # старт движения
```

**Family B — legacy PCS-only (linear) путь** (`InitMovePathL`):
```
HRIF_InitMovePathL(trackName, vel, acc, jerk, ucs, tcp)   # → "Teaching"
HRIF_PushMovePathL(trackName, paramPcs)  × N              # -или- HRIF_PushMovePaths (батчем)
HRIF_MovePathL(trackName)                                  # сам считает (~2-4с) и сразу двигается
```
Нет отдельного шага опроса "calculating" — `MovePathL` сама триггерит и расчёт, и движение.
`HRIF_ReadTrackProcess` можно опрашивать **во время** исполнения `MovePathL` для живого прогресса
(валидно только для MovePathL, не MovePathJ).

**Family C — унифицированный Path (рекомендуемый, заменяет A+B)** (`InitPath`):
```
HRIF_InitPath(nRawDataType, sPathName, dSpeedRatio, dRadius, vel, acc, jerk, ucs, tcp)
  # nRawDataType: 0=ACS(joint) → поведение как MovePathJ; 1=PCS(space) → как MovePathL
  # если путь с этим именем уже есть — удаляется; новый путь входит в "Teaching"
HRIF_PushPathPoints(sPathName, sPoints)   × N (плоский список, кратно 6, до 10 000 точек всего)
HRIF_EndPushPathPoints(sPathName)          # "Teaching complete" → авто "Calculating" → "Calculation complete"
HRIF_ReadPathState(sPathName, result)      # опрос result[0] (MovePathJ state) / result[2] (MovePathL state) до 3
HRIF_MovePathJ(sPathName)  -или-  HRIF_MovePathL(sPathName)
```
Мануал прямо говорит: `InitPath` может заменить `StartPushMovePathJ` и `InitMovePathL`; `PushPathPoints`
заменяет `PushMovePaths`. **Для нового кода предпочитать Family C.**

**Состояния пути** (общие для всех трёх семейств): `0` не обучен · `1` обучение в процессе ·
`2` расчёт (может занимать до ~10 мин для очень длинных путей; нельзя удалить в этом состоянии) ·
`3` расчёт завершён (готов к движению) · `4` обучение завершено · `5` ошибка расчёта (плохие точки — исправить
и переобучить) · `9` импортирован (из файла) · `10` постобработка после импорта.

**Почему это важно для скана стены**: строить sweep-траекторию из точек, вычисленных по скану, через Family C
с `nRawDataType=1` (PCS/пространственные точки — именно это даёт скан относительно стены), затолкать все точки,
завершить push, дождаться состояния `3`, затем `MovePathL`. `HRIF_ReadTrackProcess` — синхронизация
дозирующего инструмента с индексом точки прохода.

#### Таблица функций — Path family

| Функция | Назначение | Ключевые параметры |
|---|---|---|
| `HRIF_StartPushMovePathJ(trackName, speedRatio, radius)` | [A] старт обучения ACS-пути | speedRatio 0-1, radius≥0 мм |
| `HRIF_PushMovePathJ(trackName, paramsJ)` | [A] добавить ACS-точку (J1..J6, deg), вызвать ≥4× | paramsJ: list[6] |
| `HRIF_EndPushMovePathJ(trackName)` | [A] завершить обучение, начать расчёт | — |
| `HRIF_EndPushMovePath(trackName)` | [B] завершить обучение MovePathL (та же wire-команда `EndPushMovePath`) | — |
| `HRIF_MovePathJ(sPathName)` | Запуск рассчитанного joint-пути (любое семейство) | — |
| `HRIF_ReadMovePathJState(trackName, result)` | опрос расчёта/обучения | result[0]: см. состояния выше |
| `HRIF_UpdateMovePathJName` / `HRIF_DelMovePathJ` | переименовать/удалить [A] | — |
| `HRIF_ReadTrackProcess(result)` | живой прогресс **только MovePathL** | result[0]: 0-1 (>0.999999=готово), [1]: индекс точки |
| `HRIF_InitMovePathL(trackName, vel, acc, jerk, ucs, tcp)` | [B] старт обучения PCS-пути | acc должен "превышать" vel по формулировке мануала |
| `HRIF_PushMovePathL(trackName, paramPcs)` | [B] добавить PCS-точку, ≥4× | paramPcs: list[6] |
| `HRIF_PushMovePaths(trackName, moveType, pointsSize, points)` | батч-добавление точек (A/B) | moveType 0=ACS/1=PCS |
| `HRIF_MovePathL(sPathName)` | запуск space-пути; расчёт(~2-4с)+старт движения автоматически | — |
| `HRIF_SetMovePathOverride(MovePathOverride)` | live-множитель скорости во время исполнения | — |
| `HRIF_InitPath(nRawDataType, sPathName, dSpeedRatio, dRadius, vel, acc, jerk, ucs, tcp)` | [C, рекоменд.] унифицированный init, заменяет A+B, удаляет существующий путь с тем же именем | nRawDataType 0=ACS/1=PCS |
| `HRIF_PushPathPoints(sPathName, sPoints)` | [C] батч точек (кратно 6, до 10 000 всего), заменяет PushMovePaths | — |
| `HRIF_EndPushPathPoints(sPathName)` | [C] завершить обучение, начать расчёт | — |
| `HRIF_DelPath(sPathName)` | [C] удалить путь; не удаётся во время расчёта/постобработки | — |
| `HRIF_ReadPathList(result)` | список всех имён путей | — |
| `HRIF_ReadPathInfo(sPathName, result)` | полный дамп метаданных пути | [0] тип ACS/PCS, [1]/[3] J/L state, [2]/[4] код ошибки, [5] speedRatio, [6] radius, [7-9] vel/acc/jerk, [10-11] ucs/tcp, [12] кол-во точек, [13] первая точка |
| `HRIF_UpdatePathName(sPathName, sPathNewName)` | переименовать [C] путь | — |
| `HRIF_ReadPathState(sPathName, result)` | комбинированное состояние J/L | [0] stateJ,[1] errJ,[2] stateL,[3] errL |
| `HRIF_SetPathRefJoints(sPathName, dAcs)` | референсная поза джойнтов для IK-решателя space-пути | dAcs: list[6] deg |
| `HRIF_MovePathJOL(dVel, dAcc, dTol, RawACSpoints, nIsSetIO, ...IO маски/значения...)` | **Онлайн** планирование joint-пути: батч (2-5000 точек) + IO/аналоговые события на точку, старт немедленно — без teach/calc/run | полезно для триггера дозатора краски/шпаклёвки точно в заданных точках траектории |
| `HRIF_GetMovePathJOLIndex(result)` | опрос индекса/общего числа точек в исполняемом `MovePathJOL` | result[0]=текущий индекс, [1]=всего |

`HRIF_MovePathJOL` не следует паттерну teach→end→calc→run — ближе по духу к Servo streaming (push-and-go),
но всё равно батчевый (до 5000 точек/вызов), не по-настоящему тактовый real-time.

### 2. Servo streaming — real-time потоковое управление точка-за-точкой

Две независимые системы потоковой передачи, **не смешивать вызовы**:

**2a. `StartServo`/`PushServoJ`/`PushServoP`** (позиционный streaming):
```
HRIF_StartServo(servoTime_или_stiffness, lookaheadTime)   # один раз, до начала стриминга
цикл, каждые servoTime секунд:
    HRIF_PushServoJ(dACS)              # joint-space цель, ИЛИ
    HRIF_PushServoP(pose, ucs, tcp)    # Cartesian-space цель (через IK)
```
- Параметр `servoTime`/stiffness перегружен по версии прошивки: **до HR6.5.19** — чисто интервал обновления
  (сек, напр. `0.02`=20мс). **HR6.5.19+**: если значение в `(0,1)` — всё ещё интервал; если `>=1` —
  коэффициент жёсткости (stiffness gain; мануал рекомендует этот путь, напр. `8000` + `lookaheadTime=0.05`).
- **Жёсткое требование по таймингу**: вызывать `PushServoJ`/`PushServoP` примерно с частотой `servoTime` —
  "интервал между двумя командами позиции не должен превышать 100 циклов контроллера; иначе может нарушиться
  точность движения или даже остановиться servo". Это механизм для отслеживания живой траектории, вычисляемой
  на лету из данных скана (напр. closed-loop следование по стене), но требует плотного, без джиттера, push-цикла
  на стороне клиента.
- `PushServoJ`/`PushServoP` — часть одной сессии от одного `StartServo`.

**2b. `ServoEsJ`** (альтернативный joint streaming — **не задокументирован в данной редакции мануала**,
только в CPS.py docstrings; появляется как новое в более позднем changelog прошивки):
```
HRIF_InitServoEsJ()                                    # очистить буфер точек
HRIF_StartServoEsJ(dServoTime, dLookaheadTime)          # старт движения
цикл:
    HRIF_ReadServoEsJState(result)   # опрос; result[0]==0 "можно добавлять ещё", интервал ≥20мс
    if allowed: HRIF_PushServoEsJ(nPointSize, sPoints)  # батч до 500 точек
```
В отличие от 2a (строго одна точка на такт), `ServoEsJ` буферизован — проверяем место в очереди, пушим батч.
Более терпим к джиттеру клиента за счёт задержки буфера.
По [PushServoEsJ](https://docs.huayan-robotics.com/robotdocs/communication_protocol/servo-motion/pushservoesj.html)
индексы начинаются с 0 и продолжаются между пакетами в пределах запуска.
[ReadServoEsJState](https://docs.huayan-robotics.com/robotdocs/communication_protocol/servo-motion/readservoesjstate.html)
даёт счётчики для проверки `nCount - nIndex + nPointSize <= 5000`.

**2c. Velocity-mode streaming** (`SpeedJ`/`SpeedL`) — командуем скоростью, не позицией, на ограниченное время:
```
HRIF_SpeedJ(cmdVel[6 deg/s], acc, runtime_s)
HRIF_SpeedL(cmdVel[6: mm/s×3, deg/s×3], linearAcc, angularAcc, runtime_s)
```
Новый вызов до истечения `runtime` прошлого — досрочно завершает прошлый и продолжает с новыми параметрами
("обновление" живой команды скорости). **Смешивание семейств запрещено**: путевая команда во время активного
SpeedJ/SpeedL — ошибка; `SpeedL` во время активного `SpeedJ` (или наоборот) — робот уходит в состояние ошибки.
Остановить раньше — `GrpStop`; пауза/продолжение — `GrpInterrupt`/`GrpContinue`. `SetOverride` на эти скорости
не действует.

#### Таблица функций — Servo family

| Функция | Назначение | Ключевые параметры |
|---|---|---|
| `HRIF_StartServo(servoTime, lookaheadTime)` | старт позиционного streaming | servoTime: интервал(с) если <1, иначе stiffness gain (HR6.5.19+) |
| `HRIF_PushServoJ(dACS)` | joint-цель на такт | list[6] deg |
| `HRIF_PushServoP(pose, ucs, tcp)` | Cartesian-цель на такт (через IK) | list[6] каждый |
| `HRIF_SpeedJ(cmdVel, acc, runtime)` | joint velocity-режим на ограниченное время | deg/s, deg/s², 0.001-86400с |
| `HRIF_SpeedL(cmdVel, linearAcc, acc, runtime)` | Cartesian velocity-режим | мм/с×3+°/с×3, мм/с², °/с² |
| `HRIF_InitServoEsJ()` | сброс буфера ServoEsJ | — |
| `HRIF_StartServoEsJ(dServoTime, dLookaheadTime)` | старт буферизованного streaming | — |
| `HRIF_PushServoEsJ(nPointSize, sPoints)` | батч (≤500) точек в буфер | flat list, len=nPointSize×7, на точку индекс и J1…J6 |
| `HRIF_ReadServoEsJState(result)` | есть ли место в буфере | result[0]: 0=можно пушить, 1=нет. Далее nIndex, nCount |

### 3. Relative Tracking (лазер/датчик дистанции, часть 13)

Удержание фиксированного расстояния от поверхности по аналоговому датчику (напр. лазерный дальномер) —
концептуально близко к задаче удержания стендоффа от стены, но тут линейная калибровка (`y=dK*x+dB`),
не полный 3D point-cloud фидбек.

```
HRIF_SetMoveTraceInitParams(dK, dB, maxLimit, minLimit)   # калибровка линеаризации датчика + диапазон, раз
HRIF_SetMoveTraceUcs(direction)                            # направление поиска/подхода (только Rx,Ry,Rz, X/Y/Z игнор.)
HRIF_SetMoveTraceParams(state=1, distance, awayVel, backVel)  # стендофф-дистанция + скорости поиска, включить
HRIF_SetTrackingState(state)                                # ОТДЕЛЬНЫЙ переключатель — это для TRACKING КОНВЕЙЕРА, не лазерного стендоффа выше!
```
**Ловушка в именовании**: `HRIF_SetTrackingState` — специально для трекинга **конвейерной ленты**, НЕ для
лазерного relative tracking (тот включается полем `state` внутри `SetMoveTraceParams`). Не путать два разных
"tracking"-переключателя.

### 4. Pose Tracking (часть 14) — следование за внешней подвижной целью

Для визуального/сенсорного servoing, где внешняя система постоянно сообщает целевое смещение, а контроллер
непрерывно закрывает разницу PID-регулятором. **Это наиболее прямо релевантный примитив** для "следовать за
живой коррекцией из данных скана": кормить `SetUpdateTrackingPose` из vision/scan-пайплайна и дать PID-контуру
контроллера справляться с движением, вместо ручного стриминга сырых joint/pose команд через Servo (раздел 2).

```
HRIF_SetPoseTrackingMaxMotionLimit(dMaxLineVel, dMaxOriVel)   # safety-клэмп, раз
HRIF_SetPoseTrackingStopTimeOut(dTime)                         # авто-стоп, если обновления цели перестали приходить
HRIF_SetPoseTrackingPIDParams(dPosPID1..3, dOriPID1..3)        # дефолты 5,0.1,0 / 5,0.1,0
HRIF_SetPoseTrackingTargetPos(dX,dY,dZ,dRx,dRy,dRz)            # начальное/статическое целевое смещение (setpoint)
HRIF_SetPoseTrackingState(nState=1)                             # включить — робот начинает следовать
цикл (по мере поступления новых данных сенсора):
    HRIF_SetUpdateTrackingPose(dX,dY,dZ,dRx,dRy,dRz)            # живое измеренное смещение для PID
# завершение:
HRIF_SetPoseTrackingState(nState=0)
```
`SetPoseTrackingTargetPos` — задаёт *цель/setpoint*; `SetUpdateTrackingPose` — кормит *живое измерение*,
используемое PID-контуром для коррекции. Разные роли при одинаковой форме параметров.

### 5. Misc (часть 15) — HRApp плагины, Modbus-регистры, wait-хелпер

**HRApp**: универсальный escape hatch для вызова именованных plugin-команд (вендорские/сторонние расширения
на контроллере, напр. `FT_Plugin`). `HRIF_HRApp` — тонкая обёртка над `HRIF_HRAppCmd` (мануал рекомендует
вызывать `HRAppCmd` напрямую). В CPS.py `HRIF_HRAppCmd` дополнительно разветвляется по `isV8CPS`: в "V8"-режиме
идёт через отдельное соединение `g_plugin_clients` (ошибка `39504`, если это соединение не поднято).

**Modbus holding registers**: чтение/запись регистров на **End** (концевой) Modbus-слейве — точка интеграции
для будущего дозирующего инструмента (краска/шпаклёвка), который выставляет управление (расход, клапан) как
Modbus-регистры. Мануал отмечает: валидно "когда назначение — версия шины EtherCAT IO", т.е. предполагает, что
Modbus-мост инструмента сидит на EtherCAT-шине робота, не на произвольной внешней Modbus-сети.

```
HRIF_WriteEndHoldingRegisters(nSlaveID, nFunction, nRegAddr, nRegCount, data)
HRIF_ReadEndHoldingRegisters(nSlaveID, nFunction, nRegAddr, nRegCount, result)
```
Стандартные коды функций Modbus: `0x01` read coil, `0x02` read discrete input, `0x03` read holding register,
`0x04` read input register, `0x05` write single coil, `0x06` write single holding register, `0x0f` write multiple
coils, `0x10` write multiple holding registers. `HRIF_WriteEndHoldingRegisters` делает клиентскую проверку:
возвращает `['-1']` немедленно, если `len(data) != nRegCount` (без сетевого round-trip в этом случае — отличается
от обычного протокола nRet, возвращает список, не int).

**`waitMovementDone(result)`**: хелпер поллинга (не прямая wire-команда) — цикл `ReadCurFSM` каждые 100мс до
выхода из состояния `25` ("moving"). Использовать после любой блокирующей команды пути
(`MovePathJ`/`MovePathL`), чтобы знать, когда безопасно слать следующую. Возвращает `39505` при пустом `result`
от `ReadCurFSM`, либо исходный nRet при ошибке самого чтения.

**`ReadFloat`/`WriteFloat`/`ReadDint`/`WriteDint`** (строки 6836-6886, модульные функции, не методы класса) —
кодирование/декодирование 32-битного float или знакового int в пару 16-битных регистров (порядок hi-lo
управляется `reverse`), для использования вместе с holding-register функциями, когда пара регистров
представляет float/wide-int, а не сырое 16-битное значение. *Примечание*: `WriteDint` требует `result` как
обязательный keyword-only без дефолта — похоже на баг (несогласованно с сигнатурами соседей), не копировать
этот паттерн при обёртке в `modules/elfin/`.

### Сквозные заметки для `modules/elfin/`

- **Конвенция result-списка**: каждое "чтение" ждёт `result = []` и мутирует его; возврат `nRet` сообщает
  успех/неудачу, не данные. Будущая обёртка `modules/elfin/` вероятно должна прятать это и возвращать
  `(nRet, parsed_result)` или райзить исключение при nRet != 0.
- **Три Path-семейства + два Servo-семейства + Pose Tracking** — взаимно исключающие режимы движения на
  контроллере. Обёртка должна моделировать это как state machine/enum, чтобы нельзя было, например, вызвать
  `PushServoJ` во время активного `MovePathL`, или переключить `SpeedJ`→`SpeedL` и спровоцировать документированную ошибку.
- Для задачи "скан стены + коррекция" (roadmap этап 3) — **Pose Tracking (часть 4)** наиболее естественна для
  непрерывного visual/scan-коррекционного цикла; унифицированный **Path family C** — для заранее спланированного
  sweep-прохода по отсканированной стене.
- Единицы несогласованы по семействам намеренно: джойнты всегда в градусах, Cartesian — мм/градусы — внимательно
  переносить константы (например, `jerk` для PathL описан мануалом как "должен быть больше скорости" —
  странное правило валидации, перепроверить эмпирически).

---

## Общие наблюдения по всему SDK (для будущего `modules/elfin/`)

1. **Критический баг-риск**: `_waitMotion` (используется `waitMoveDone`/`waitBlendingDone`) вызывает
   `os._exit(0)` при ошибке/estop — убивает весь процесс без исключения. Собственный poll-loop на
   `HRIF_ReadRobotState`, который райзит исключение вместо падения процесса — обязателен для модуля,
   особенно если он будет жить в одном процессе с ferret-пайплайном (этап 3 roadmap).
2. **Несколько найденных противоречий документации** требуют эмпирической проверки на реальном
   контроллере перед тем, как закладываться в код модуля: направление `HRIF_SetCollideLevel`,
   нумерация режимов `HRIF_SetBoxAOMode` (1/2) vs `HRIF_ReadBoxAO` (0/1), порядок параметров
   `nMoveCType` в `HRIF_MoveC`, построение команды в `HRIF_ReadAllBox{CI,DI,CO,DO}`.
3. **Баг обёртки**: `HRIF_SetMaxPcsRange` хардкодит Rx/Ry/Rz лимиты в ±180°, игнорируя переданные
   значения — работают честно только XYZ-лимиты.
4. **Бринг-ап последовательность** (единая для всего SDK): `Connect` → `Connect2Box` → `Electrify` →
   `Connect2Controller` → (`SetSimulation` только пока выключен) → `GrpEnable` → готов двигаться.
   Проверять переходы через `waitFSM`/`ReadCurFSM`, не через произвольный `sleep()`.
5. **Для roadmap-этапа 3** ("снимок + перемещение робота", RANSAC-плоскость → отклонение →
   корректирующее движение) наиболее релевантные находки: `HRIF_CalUcsPlane` (3 точки скана → UCS
   плоскости стены), `HRIF_MoveL`/`HRIF_WayPoint` с seed-джойнтами (точечная коррекция), Pose Tracking
   (часть 4 раздела 5) для непрерывного слежения, `HRIF_MoveZ` для растрового покрытия area инструментом.
