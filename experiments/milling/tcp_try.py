r"""Фрезеровка: TCP шпинделя -- где кончик фрезы относительно фланца (X, Y, Z), по касаниям ОДНОЙ точки.
Подробности -- rawshan/processes/milling/README.md.

Рука САМА НЕ ДВИГАЕТСЯ: скрипт только читает позы и считает; подводите руку джогом с пульта.
Активный TCP контроллера НЕ меняется. Шпиндель ВЫКЛЮЧЕН и обесточен; касайтесь медленно (2-5 мм/с).

Нужно неподвижное остриё на столе (гвоздь / кернер / второй гравёр в тисках остриём вверх). Каждое касание --
кончик фрезы в остриё, руку при этом наклонять по-разному: 1-е вертикально, остальные на 20-35° в разные
стороны, хорошо бы в 1-2 из них повернуть руку вокруг оси шпинделя на ~90°. 4-6 касаний.

Запуск из корня репо, сервер Rawshan закрыть:
    .\.venv\Scripts\python.exe experiments\milling\tcp_try.py
"""
import json
import os
import time

import rawshan.hw.arm  # noqa: F401  (puts vendor/elfin-sdk on sys.path for CPS)
from CPS import CPSClient  # noqa: E402
from rawshan.core.paths import calib_file  # noqa: E402
from rawshan.processes.milling import tcp as T  # noqa: E402

HOST, BOX, RBT = "192.168.157.2", 0, 0
STORE = calib_file("milling.json")         # the milling process reads the TCP from here
cps = CPSClient()


def call(fn, *args, what=""):
    res = []
    n = fn(*args, res)
    if n != 0:
        err = []
        cps.HRIF_GetErrorCodeStr(BOX, n, err)
        raise RuntimeError(f"{what or fn.__name__}: код {n} {err[0] if err else ''}")
    return res


def fl(res, k=6):
    return [float(v) for v in res[:k]]


def fmt(p, k=6):
    return "[" + ", ".join(f"{v:9.2f}" for v in p[:k]) + "]"


def flange():
    """Flange pose -- the controller's ACTIVE TCP must be zero (checked at start)."""
    return fl(call(cps.HRIF_ReadActTcpPos, BOX, RBT, what="ReadActTcpPos"))


def touch(poses):
    input(f"\nКасание {len(poses) + 1}: кончик фрезы в остриё, рука наклонена иначе, чем раньше. [Enter]")
    p = flange()
    poses.append(p)
    print(f"  фланец: {fmt(p)}")


def compute(poses):
    try:
        s = T.solve(poses)
    except T.TcpError as e:
        print("  ", e)
        return None
    print(f"\nTCP, наш расчёт по {len(poses)} касаниям: X {s['tcp'][0]:.2f}  Y {s['tcp'][1]:.2f}  Z {s['tcp'][2]:.2f} мм "
          f"(разброс наклонов {s['spread_deg']}°)")
    print(f"остриё в базе: {fmt(s['point'], 3)}")
    for i, r in enumerate(s["residuals"]):
        print(f"  касание {i + 1}: промах {r:.2f} мм" + ("   <-- переснять?" if r > max(0.6, 2 * s["rms"]) else ""))
    print(f"средний промах {s['rms']:.2f} мм -- " + ("хорошо" if s["rms"] <= 0.4 else "терпимо" if s["rms"] <= 0.8 else
                                                    "плохо: переснимите худшие касания"))
    if len(poses) >= 4:
        try:
            c = fl(call(cps.HRIF_CalTcp4P, BOX, *poses[:4], what="CalTcp4P"), 11)
            q = {0: "хорошо", 1: "плохо", 2: "аномалия"}.get(int(c[6]), str(c[6]))
            bad = [i + 1 for i in range(4) if int(c[7 + i]) == 0]
            d = sum((a - b) ** 2 for a, b in zip(c[:3], s["tcp"])) ** 0.5
            print(f"контроллер CalTcp4P (касания 1-4): X {c[0]:.2f}  Y {c[1]:.2f}  Z {c[2]:.2f}  качество: {q}"
                  + (f", выбиваются: {bad}" if bad else "") + f";  расхождение с нашим {d:.2f} мм")
        except RuntimeError as e:
            print("контроллер не посчитал:", e)
    return s


def live(tcp):
    print("\nС этим TCP -- кончик фрезы в базе. Держите кончик в острие и меняйте наклон: числа должны стоять "
          "(±0.5 мм). Ctrl+C -- назад.")
    try:
        while True:
            print("\r  кончик: " + fmt(T.tip(flange(), tcp), 3) + "   ", end="", flush=True)
            time.sleep(0.3)
    except KeyboardInterrupt:
        print()


def save(s):
    try:
        with open(STORE, encoding="utf-8") as f:
            d = json.load(f)
    except (OSError, ValueError):
        d = {}
    d.update(tcp_mm=s["tcp"], tcp_at=time.strftime("%Y-%m-%d %H:%M"), tcp_rms_mm=s["rms"],
             tool_len_mm=s["tcp"][2])
    os.makedirs(os.path.dirname(STORE), exist_ok=True)
    with open(STORE, "w", encoding="utf-8") as f:
        json.dump(d, f, ensure_ascii=False, indent=1)
    print(f"записал в {STORE} -- фрезеровка возьмёт его при следующем запуске сервера")


def main():
    n = cps.HRIF_Connect(BOX, HOST, 10003)
    try:
        ok = n == 0 and cps.HRIF_IsConnected(BOX) and len(call(cps.HRIF_ReadCurFSM, BOX, RBT, what="ReadCurFSM")) > 0
    except Exception:  # noqa: BLE001
        ok = False
    if not ok:
        print(f"НЕТ СВЯЗИ с контроллером {HOST}. Сервер Rawshan закрыт? ping 192.168.157.2 отвечает?")
        cps.HRIF_DisConnect(BOX)
        return
    try:
        cur = fl(call(cps.HRIF_ReadCurTCP, BOX, RBT, what="ReadCurTCP"))
        if any(abs(v) > 1e-6 for v in cur):
            print("Активный TCP контроллера НЕ нулевой:", fmt(cur), "-- выберите на пульте TCP по умолчанию и "
                  "перезапустите: касания снимаются по фланцу")
            return
        print("связь есть, активный TCP нулевой (снимаем позы фланца)")
        poses, s = [], None
        while True:
            print(f"\nкасаний: {len(poses)}.  1 -- касание   2 -- посчитать   3 -- проверка вживую   "
                  "4 -- сохранить для фрезеровки   5 -- убрать последнее   0 -- выход")
            c = input("> ").strip()
            if c == "1":
                touch(poses)
            elif c == "2":
                s = compute(poses)
            elif c == "3":
                live(s["tcp"]) if s else print("сначала 2")
            elif c == "4":
                save(s) if s else print("сначала 2")
            elif c == "5" and poses:
                poses.pop()
                print("убрал, касаний:", len(poses))
            elif c == "0":
                break
    finally:
        cps.HRIF_DisConnect(BOX)


if __name__ == "__main__":
    main()
