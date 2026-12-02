r"""Фрезеровка, шаг 1: разобраться с UCS на контроллере Elfin. Подробности -- rawshan/processes/milling/README.md.

Рука САМА НЕ ДВИГАЕТСЯ: скрипт только читает позы и считает. Руку двигаете вы, джогом с пульта.
Активная UCS контроллера НЕ меняется (SetUCS / SetUCSByName не вызываются) -- скан и смена инструмента
видят те же координаты, что и раньше. Единственная запись -- пункт 5 «сохранить» (ConfigUCS): добавляет
в список UCS контроллера новую именованную, с подтверждением.

Запуск из корня репо, сервер Rawshan лучше закрыть (чтобы два клиента не тянули контроллер):
    .\.venv\Scripts\python.exe experiments\milling\ucs_try.py
"""
import json
import os
import time

import rawshan.hw.arm  # noqa: F401  (puts vendor/elfin-sdk on sys.path for CPS)
from CPS import CPSClient  # noqa: E402
from rawshan.core.paths import DATA_DIR, REPO as ROOT  # noqa: E402
from rawshan.processes.milling import ucs as U  # noqa: E402

HOST, BOX, RBT = "192.168.157.2", 0, 0
LAST = os.path.join(DATA_DIR, "milling", "ucs_try_last.json")      # data/ is not in git
cps = CPSClient()


def call(fn, *args, what=""):
    res = []
    n = fn(*args, res)
    if n != 0:
        err = []
        cps.HRIF_GetErrorCodeStr(BOX, n, err)
        raise RuntimeError(f"{what or fn.__name__}: код {n} {err[0] if err else ''}")
    return res


def floats(res, k=6):
    return [float(v) for v in res[:k]]


def fmt(p, k=6):
    return "[" + ", ".join(f"{v:9.2f}" for v in p[:k]) + "]"


def pose():
    """Current TCP pose -- in the controller's ACTIVE TCP / UCS (see info())."""
    return floats(call(cps.HRIF_ReadActTcpPos, BOX, RBT, what="ReadActTcpPos"))


def info():
    print("\n--- TCP / UCS на контроллере ---")
    tcp = floats(call(cps.HRIF_ReadCurTCP, BOX, RBT, what="ReadCurTCP"))
    cur = floats(call(cps.HRIF_ReadCurUCS, BOX, RBT, what="ReadCurUCS"))
    print("активный TCP:", fmt(tcp))
    print("активная UCS:", fmt(cur), "" if not any(abs(v) > 1e-6 for v in cur) else
          "   <-- НЕ нулевая: точки ниже снимаются в ней, а не в базе!")
    for kind, lst, by_name in (("TCP", cps.HRIF_ReadTCPList, cps.HRIF_ReadTCPByName),
                               ("UCS", cps.HRIF_ReadUCSList, cps.HRIF_ReadUCSByName)):
        names = [n for n in call(lst, BOX, RBT, what=f"Read{kind}List") if n]
        print(f"сохранённые {kind} ({len(names)}):")
        for n in names:
            try:
                print(f"   {n:20s}", fmt(floats(call(by_name, BOX, RBT, n, what=f"Read{kind}ByName"))))
            except RuntimeError as e:
                print(f"   {n:20s} ? {e}")
    print("поза сейчас: ", fmt(pose()))
    return tcp


def teach(points):
    print("\nПодведите кончик инструмента джогом с пульта и нажимайте Enter:")
    hints = ["точка 1 -- НАЧАЛО (угол детали)",
             "точка 2 -- вдоль края, направление +X (подальше, 10-30 см)",
             "точка 3 -- в стороне от края, сторона +Y (подальше), в той же плоскости"]
    for i, h in enumerate(hints):
        input(f"  {h}  [Enter]")
        p = pose()
        points[i] = p[:3]
        print(f"    запомнил: {fmt(p, 3)}")


def compute(points):
    if any(p is None for p in points):
        print("сначала пункт 2 -- три точки")
        return None
    try:
        ours = U.from_3_points(*points)
    except U.UcsError as e:
        print("плохие точки:", e)
        return None
    print("\nUCS, наш расчёт:       ", fmt(ours))
    try:
        ctl = floats(call(cps.HRIF_CalUcsPlane, BOX, *points, what="CalUcsPlane"))
        print("UCS, контроллер:       ", fmt(ctl))
        dpos = sum((a - b) ** 2 for a, b in zip(ours[:3], ctl[:3])) ** 0.5
        print(f"расхождение: начало {dpos:.2f} мм, поворот {U.axis_angle_deg(ours, ctl):.2f} град")
        if dpos > 1 or U.axis_angle_deg(ours, ctl) > 0.5:
            print("  контроллер строит оси иначе -- запишите, какие точки он считает началом и осью X")
    except RuntimeError as e:
        ctl = None
        print("контроллер не посчитал:", e)
    for i, p in enumerate(points):
        print(f"  точка {i + 1} в нашей UCS: {fmt(U.to_ucs(ours, p), 3)}")
    save_local(points, ours, ctl)
    return ours


def live(u, tcp):
    if u is None:
        print("сначала пункт 3")
        return
    print("\nДвигайте руку джогом с пульта. Ctrl+C -- назад в меню.")
    print("          база (X, Y, Z)                    наша UCS (X, Y, Z)              контроллер Base2UcsTcp")
    try:
        while True:
            p = pose()
            mine = U.to_ucs(u, p)
            try:
                ctl = fmt(floats(call(cps.HRIF_Base2UcsTcp, BOX, p, tcp, u, what="Base2UcsTcp")), 3)
            except RuntimeError as e:
                ctl = str(e)[:30]
            print(f"\r{fmt(p, 3)}   {fmt(mine, 3)}   {ctl}   ", end="", flush=True)
            time.sleep(0.3)
    except KeyboardInterrupt:
        print()


def save_ctl(u):
    if u is None:
        print("сначала пункт 3")
        return
    name = input("имя для UCS на контроллере (латиница, например cnc_table1): ").strip()
    if not name or not name.replace("_", "").isalnum() or not name.isascii():
        print("имя: латиница, цифры и _")
        return
    if input(f"Записать UCS «{name}» в список контроллера (активная UCS не меняется)? y/n: ").strip().lower() != "y":
        return
    n = cps.HRIF_ConfigUCS(BOX, name, u)
    print("ConfigUCS:", "OK" if n == 0 else f"код {n}")
    names = [x for x in call(cps.HRIF_ReadUCSList, BOX, RBT, what="ReadUCSList") if x]
    print("список UCS теперь:", names)


def save_local(points, ours, ctl):
    os.makedirs(os.path.dirname(LAST), exist_ok=True)
    with open(LAST, "w", encoding="utf-8") as f:
        json.dump(dict(time=time.strftime("%Y-%m-%d %H:%M:%S"), points=points, ucs_ours=ours, ucs_controller=ctl),
                  f, ensure_ascii=False, indent=1)
    print("сохранил в", os.path.relpath(LAST, ROOT))


def main():
    n = cps.HRIF_Connect(BOX, HOST, 10003)
    try:
        ok = n == 0 and cps.HRIF_IsConnected(BOX) and len(call(cps.HRIF_ReadCurFSM, BOX, RBT, what="ReadCurFSM")) > 0
    except Exception:            # noqa: BLE001 -- the SDK throws all sorts on a dead socket
        ok = False
    if not ok:
        print(f"\nНЕТ СВЯЗИ с контроллером {HOST}:10003 (connect={n}). Проверьте:\n"
              "  1) сервер Rawshan закрыт (он держит своё подключение): Get-Process python | Stop-Process\n"
              f"  2) ping {HOST} отвечает (TTL=63); если нет -- на маке sudo ~/rawshan-nat.sh, адаптер en8 на месте\n"
              "  3) на пульте робот включён, нет аварийного стопа")
        cps.HRIF_DisConnect(BOX)
        return
    print("связь с контроллером есть")
    points, u = [None, None, None], None
    try:
        tcp = info()
        while True:
            print("\n1 -- TCP/UCS на контроллере   2 -- снять 3 точки   3 -- посчитать UCS")
            print("4 -- живые координаты в UCS   5 -- сохранить UCS на контроллер   0 -- выход")
            c = input("> ").strip()
            if c == "1":
                tcp = info()
            elif c == "2":
                teach(points)
            elif c == "3":
                u = compute(points)
            elif c == "4":
                live(u, tcp)
            elif c == "5":
                save_ctl(u)
            elif c == "0":
                break
    finally:
        cps.HRIF_DisConnect(BOX)


if __name__ == "__main__":
    main()
