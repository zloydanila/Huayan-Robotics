r"""Фрезеровка: вторая проба формата PushServoEsJ. РУКА НЕ ДВИГАЕТСЯ.

Первая проба (servo_format_try.py, 2026-12-14, прошивка HR6.5.23e.beta): на точки через запятую -- всегда 20007
«Command format error». Параметр в CPS.py называется sPoints: у Huayan «s» -- строка, похоже, каждая точка --
одна строка, а значения внутри неё разделены не запятой. Здесь пробуются разделители внутри точки и скобки.
7 значений на точку (суставы + время) НЕ пробуются: при сдвиге разбора сустав получил бы чужое значение.

Везде отправляется ТЕКУЩАЯ поза суставов. Варианты, где неверный разбор дал бы другую позу (нули и т. п.),
не пробуются. После каждого варианта GrpStop. Рука на аварийной кнопке на всякий случай.

Запуск из корня репо, сервер фрезеровщика ЗАКРЫТЬ:
    Mac:     .venv-mac/bin/python experiments/milling/servo_format_try2.py
    Windows: .\.venv\Scripts\python.exe experiments\milling\servo_format_try2.py
Журнал: data/milling/servo_format_try2_*.json. Пришлите весь вывод.
"""
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import path_try as PT  # noqa: E402
import servo_format_try as SF  # noqa: E402  (show, raw, stop, wait_standby, журнал)

cps, BOX, RBT = PT.cps, PT.BOX, PT.RBT


def esj(title, size, body, servo_time=0.01, look=0.05):
    """Один вариант: Init + Start + PushServoEsJ с телом body как есть. -> код Push."""
    print(f"\n== {title}")
    if not SF.wait_standby(1.0):
        print("  робот не в StandBy -- пропускаю")
        return None
    n = cps.HRIF_InitServoEsJ(BOX, RBT)
    if n:
        SF.show("InitServoEsJ", f"InitServoEsJ,{RBT},;", n, [])
    n = cps.HRIF_StartServoEsJ(BOX, RBT, servo_time, look)
    if n:
        SF.show("StartServoEsJ", f"StartServoEsJ,{RBT},{servo_time},{look},;", n, [])
    cmd = f"PushServoEsJ,{RBT},{size},{body},;"
    code, r = SF.raw(cmd)
    SF.show(f"PushServoEsJ size={size}", cmd, code, r)
    time.sleep(0.3)
    st = []
    cps.HRIF_ReadServoEsJState(BOX, RBT, st)
    print(f"  ReadServoEsJState после: {st};  суставы: {PT.fmt(PT.joints())}")
    SF.stop()
    return code


def main():
    n = cps.HRIF_Connect(BOX, PT.HOST, 10003)
    try:
        ok = n == 0 and cps.HRIF_IsConnected(BOX) and len(PT.call(cps.HRIF_ReadCurFSM, BOX, RBT)) > 0
    except Exception:            # noqa: BLE001
        ok = False
    if not ok:
        print(f"\nНЕТ СВЯЗИ с контроллером {PT.HOST}:10003 (connect={n}). Сервер фрезеровщика закрыт?")
        cps.HRIF_DisConnect(BOX)
        return
    found = []
    try:
        code, txt = PT.fsm()
        print("состояние:", code, txt)
        if code != PT.STANDBY:
            print("Робот не в StandBy (33): снимите аварию / включите на пульте и запустите снова.")
            return
        j = [round(v, 3) for v in PT.joints()]
        print("суставы сейчас:", PT.fmt(j))
        if input("\nРука НЕ должна двигаться: везде отправляется текущая поза. Enter -- начать, n -- выход: ").strip().lower() == "n":
            return
        s = [f"{v:.3f}" for v in j]
        variants = [
            ("пробел внутри точки", 1, " ".join(s)),
            ("| внутри точки", 1, "|".join(s)),
            ("# внутри точки", 1, "#".join(s)),
            ("/ внутри точки", 1, "/".join(s)),
            (": внутри точки", 1, ":".join(s)),
            ("_ внутри точки", 1, "_".join(s)),
            ("[...] через запятую", 1, "[" + ",".join(s) + "]"),
            ("{...} через запятую", 1, "{" + ",".join(s) + "}"),
            ("(...) через запятую", 1, "(" + ",".join(s) + ")"),
            ("[...] через пробел", 1, "[" + " ".join(s) + "]"),
            ("2 точки через пробел, между точками запятая", 2, " ".join(s) + "," + " ".join(s)),
            ("2 точки через |, между точками запятая", 2, "|".join(s) + "," + "|".join(s)),
        ]
        for title, size, body in variants:
            if esj(title, size, body) == 0:
                found.append(title)
        print("\n================ ИТОГ ================")
        print("приняты (код 0):", found if found else "ни один -- остаётся ServoJ или вопрос в поддержку Huayan")
    finally:
        try:
            cps.HRIF_GrpStop(BOX, RBT)
        finally:
            cps.HRIF_DisConnect(BOX)
        os.makedirs(PT.OUT, exist_ok=True)
        fn = os.path.join(PT.OUT, "servo_format_try2_" + time.strftime("%Y%m%d_%H%M%S") + ".json")
        with open(fn, "w", encoding="utf-8") as f:
            json.dump(dict(found=found, log=SF.LOG), f, ensure_ascii=False, indent=1)
        print("журнал:", os.path.relpath(fn, PT.ROOT))


if __name__ == "__main__":
    main()
