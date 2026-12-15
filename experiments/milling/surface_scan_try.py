r"""Фрезеровка: карта Z детали СКАНОМ -- рука ведёт камеру над траекторией программы, кадры сшиваются в карту.

Порядок: загрузили G-code -> задали UCS касаниями (лучше 4) -> этот скрипт -> карта Z.
  1. кадр 0 -- там, где вы поставили руку (камера 18-28 см от детали, та же ориентация, что при касаниях);
  2. по размеру кадра 0 -- сетка кадров с перекрытием, но ТОЛЬКО там, где идёт фреза по G-code (пустые места
     программы не снимаются); рука едет сдвигами параллельно детали, на той же высоте и с той же ориентацией;
  3. в каждой позиции -- стоп, 24 кадра ИК+глубины (код «Снять кадр» фрезеровщика), поза фланца;
  4. кадры кладутся в оси UCS по позе руки и hand-eye, выравниваются по перекрытиям, карта сажается на
     касания UCS (убирает наклон от погрешности hand-eye), ошибка -- «по очереди» на касаниях.

Где кончик фрезы относительно камеры ВБОК, касания UCS не дают (все касания с одной ориентацией: сдвинь фрезу
вбок -- касания те же). Это свойство кронштейна, его находят ОДИН РАЗ: клик по чёткой метке (крестик маркером
ровно в точке касания 1) -> calib/milling_camera_tip.json. Дальше при любой UCS кликов нет. Переснять (--click)
-- только если сняли или перевесили фрезу или камеру. Z при этом всегда берётся по касаниям.

Карта во фрезеровщик НЕ подставляется -- это проба. Сначала смотрим, сходится ли с касаниями.

РУКА ДВИГАЕТСЯ. Перед движением скрипт показывает все позиции (база, мм) и проверяет их IK. Фреза идёт на той
же высоте, что сейчас: поставьте так, чтобы фреза была над деталью с запасом, камера 18-28 см от детали
(дальше ~31 см глубины нет). Шпиндель выключен. Рука на аварийной кнопке.

Mac, из корня репо, фрезеровщик ЗАКРЫТ (камера и контроллер -- одному клиенту):
    sudo -E PYTHONPATH="$PWD" .venv-mac/bin/python experiments/milling/surface_scan_try.py --program Gerb_A4_V30.nc --zero=-4,-2.8
    sudo chown -R $(whoami) data calib Log        # после: файлы, созданные под sudo
Пересчитать уже отснятое без робота:
    sudo -E PYTHONPATH="$PWD" .venv-mac/bin/python experiments/milling/surface_scan_try.py --solve data/milling/surface_scan/<время>
Параметры: --ucs <имя> (по умолчанию последняя созданная), --zero=X,Y (ноль программы в UCS, по умолчанию из UCS),
--overlap 0.6, --step 5 (шаг карты, мм), --click (заново найти смещение фрезы по метке), --no-fit, --maxz 30,
--margin 10 (запас вокруг программы, мм), --vel 40 (мм/с), --whole (снимать всю область, не только траекторию).
"""
import argparse
import json
import math
import os
import sys
import threading
import time
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

from rawshan.core.paths import DATA_DIR, REPO, calib_file  # noqa: E402
from rawshan.processes.milling import ucs as U  # noqa: E402
from rawshan.processes.milling import programs  # noqa: E402
from rawshan.processes.milling.surface_camera import Shot  # noqa: E402

OUT = os.path.join(DATA_DIR, "milling", "surface_scan")
ZERO6 = [0.0] * 6
STANDBY = 33
MAX_SHOTS = 40
ORIENT_TOL_DEG = 0.3      # ориентация фланца при съёмке = как при касаниях UCS
TIP_FILE = calib_file("milling_camera_tip.json")   # кончик фрезы во фланце -- по одной хорошей метке, один раз
TILT_MAX_DEG = 25.0       # с известным кончиком фрезы камеру можно наклонить (против засвета)
MAX_SEAM_MM = 3.0         # выравнивание кадров по Z больше этого -- что-то не так (hand-eye, засвет)


# --- данные UCS и программы ---------------------------------------------------------------------------

def load_ucs(name):
    store = json.load(open(calib_file("milling.json"), encoding="utf-8"))
    items = store.get("ucs", {})
    if not items:
        raise SystemExit("В calib/milling.json нет сохранённых UCS. Задайте UCS во фрезеровщике")
    if name is None:
        name = max(items, key=lambda k: items[k].get("created", ""))
    if name not in items:
        raise SystemExit(f"Нет UCS «{name}». Есть: {', '.join(items)}")
    u = items[name]
    pose = [float(v) for v in u["pose"]]
    corners = [U.to_ucs(pose, p) if p else None for p in u.get("points", [])]
    rpy = u.get("fixed_rpy") or pose[3:6]
    return name, pose, corners, [float(v) for v in rpy], [float(v) for v in u.get("zero", [0, 0, 0])]


def program_area(name, zero, margin):
    prog, _ = programs.parse_saved(name)
    if not prog.ok:
        raise SystemExit(f"Программа с ошибками: {prog.errors[:3]}")
    xy = np.array([p[:2] for m in prog.moves for p in m.pts]) + np.asarray(zero[:2])
    cut = np.array([p[:2] for m in prog.moves if m.kind == "cut" for p in m.pts]) + np.asarray(zero[:2])
    lo, hi = xy.min(0) - margin, xy.max(0) + margin
    return lo, hi, (xy.min(0), xy.max(0)), (cut if len(cut) else xy)


def tip_load(ucs_pose, rpy):
    """Сохранённый кончик во фланце -> вектор фланец->кончик в осях этой UCS (при ориентации касаний)."""
    if not os.path.isfile(TIP_FILE):
        return None
    t = np.asarray(json.load(open(TIP_FILE, encoding="utf-8"))["tip_flange"], float)
    return U.rot(*ucs_pose[3:6]).T @ U.rot(*rpy) @ t


def tip_save(offset, ucs_pose, rpy, info):
    t = U.rot(*rpy).T @ U.rot(*ucs_pose[3:6]) @ np.asarray(offset, float)
    json.dump(dict(tip_flange=[round(float(v), 3) for v in t], created=time.strftime("%Y-%m-%d %H:%M"), **info),
              open(TIP_FILE, "w"), ensure_ascii=False, indent=1)
    print(f"  сохранено: кончик фрезы во фланце {np.round(t, 1).tolist()} мм -> {os.path.relpath(TIP_FILE, REPO)}")


# --- робот (только SDK, как в path_try.py) ------------------------------------------------------------

def robot():
    import path_try as PT
    return PT


def fk(PT, joints):
    return [float(v) for v in PT.call(PT.cps.HRIF_GetForwardKin, PT.BOX, PT.RBT, list(joints), ZERO6, ZERO6,
                                      what="GetForwardKin")[:6]]


def ik(PT, pose, seed):
    return [float(v) for v in PT.call(PT.cps.HRIF_GetInverseKin, PT.BOX, PT.RBT, [round(v, 4) for v in pose],
                                      [round(v, 4) for v in seed], ZERO6, ZERO6, what="GetInverseKin")[:6]]


def flange_now(PT):
    return fk(PT, PT.joints())


def move_and_wait(PT, target, seed, vel, acc, timeout=60.0):
    n = PT.cps.HRIF_MoveL(PT.BOX, PT.RBT, [round(v, 4) for v in target], [round(v, 4) for v in seed], "TCP", "Base",
                          vel, acc, 0.0, 0, 0, 0, "scan")
    if n != 0:
        e = []
        PT.cps.HRIF_GetErrorCodeStr(PT.BOX, n, e)
        raise RuntimeError(f"MoveL: код {n} {e[0] if e else ''}")
    t0, moving, still = time.monotonic(), False, None
    while True:
        code, _ = PT.fsm()
        now = time.monotonic() - t0
        moving = moving or code != STANDBY
        if code == STANDBY and (moving or now > 1.0):
            still = still if still is not None else now
            if now - still > 0.3:
                break
        else:
            still = None
        if now > timeout:
            PT.cps.HRIF_GrpStop(PT.BOX, PT.RBT)
            raise RuntimeError("переезд не закончился за минуту -- СТОП")
        time.sleep(0.05)
    p = flange_now(PT)
    if math.dist(p[:3], target[:3]) > 0.5:
        raise RuntimeError(f"рука не дошла до позиции: промах {math.dist(p[:3], target[:3]):.2f} мм")
    return p


# --- съёмка -------------------------------------------------------------------------------------------

def shoot(ucs_pose, flange):
    from rawshan.processes.milling.surface_camera import capture
    shot = capture(ucs_pose, flange, threading.Event())
    return shot


def footprint(shot):
    """Где кадр реально видит глубину: прямоугольник в осях UCS (мм) и центр."""
    v, u = np.nonzero(shot.depth > 0)
    if len(u) < 1000:
        return None
    pick = np.random.default_rng(0).choice(len(u), min(len(u), 20000), replace=False)
    xyz = shot._project(u[pick], v[pick], shot.depth[v[pick], u[pick]])
    near = np.abs(xyz[:, 2] - np.median(xyz[:, 2])) < 20      # только сама деталь, без стены/фона за ней
    xyz = xyz[near] if near.sum() > 500 else xyz
    lo, hi = np.percentile(xyz[:, :2], [5, 95], axis=0)
    return lo, hi


def save_shot(folder, i, shot, flange):
    d = os.path.join(folder, f"shot_{i:02d}")
    os.makedirs(d, exist_ok=True)
    np.savez_compressed(os.path.join(d, "depth.npz"), depth=np.round(shot.depth * 20).astype(np.uint16))
    if shot.jpeg:
        with open(os.path.join(d, "preview.jpg"), "wb") as f:
            f.write(shot.jpeg)
    k = shot.intr
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = shot.R, shot.t
    json.dump(dict(flange=flange, transform=T.tolist(), info=shot.info, blocked=shot.blocked,
                   intr=dict(width=k.width, height=k.height, fx=k.fx, fy=k.fy, cx=k.cx, cy=k.cy)),
              open(os.path.join(d, "meta.json"), "w"), ensure_ascii=False, indent=1)


def load_shots(folder, ucs_pose=None):
    """ucs_pose задан -- переложить кадры заново по сохранённой позе фланца и ТЕКУЩЕЙ калибровке камеры
    (после новой hand-eye старые сканы пересчитываются без робота)."""
    calib = None
    if ucs_pose is not None:
        from rawshan.calib.to_base import calibration
        from rawshan.processes.milling.surface_camera import transform_for
        calib = calibration()
    shots = []
    for name in sorted(os.listdir(folder)):
        d = os.path.join(folder, name)
        if not (name.startswith("shot_") and os.path.isdir(d)):
            continue
        meta = json.load(open(os.path.join(d, "meta.json"), encoding="utf-8"))
        depth = np.load(os.path.join(d, "depth.npz"))["depth"].astype(np.float32) / 20.0
        jpeg = open(os.path.join(d, "preview.jpg"), "rb").read() if os.path.isfile(os.path.join(d, "preview.jpg")) else b""
        T = np.array(meta["transform"]) if calib is None else transform_for(ucs_pose, meta["flange"], calib)
        s = Shot(depth, SimpleNamespace(**meta["intr"]), T, jpeg,
                 info=meta.get("info", ""), blocked=meta.get("blocked", ""))
        shots.append(s)
    return shots


# --- план позиций -------------------------------------------------------------------------------------

def plan(lo, hi, fp, overlap, path=None):
    """Центры кадров (оси UCS, мм), змейкой. fp -- (lo, hi) кадра 0. path -- точки траектории фрезы: кадры,
    в середину которых (80 % кадра) не попадает ни одна точка траектории, выкидываются."""
    size = fp[1] - fp[0]
    step = np.maximum(size * (1 - overlap), 10.0)
    centers = []
    axes = []
    for a in range(2):
        span = hi[a] - lo[a]
        if span <= size[a]:
            axes.append([(lo[a] + hi[a]) / 2])
            continue
        n = int(math.ceil((span - size[a]) / step[a])) + 1
        axes.append(np.linspace(lo[a] + size[a] / 2, hi[a] - size[a] / 2, n).tolist())
    for j, y in enumerate(axes[1]):
        row = axes[0] if j % 2 == 0 else axes[0][::-1]
        centers += [(x, y) for x in row]
    if path is not None and len(path):
        half = 0.4 * size + 1e-9
        keep = [c for c in centers if np.any(np.all(np.abs(path - np.asarray(c)) <= half, axis=1))]
        centers = keep or centers
    return centers, size, step


# --- после съёмки: метки, сшивка, карта ---------------------------------------------------------------

def pick_marks(shots, corners):
    """Окно OpenCV: n/p -- кадр, 1-4 -- номер касания, клик -- центр метки, Enter -- готово, Esc -- выход."""
    import cv2
    previews = []
    for s in shots:
        img = cv2.imdecode(np.frombuffer(s.jpeg, np.uint8), cv2.IMREAD_COLOR) if s.jpeg else None
        if img is None:
            g = cv2.normalize(s.depth, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
            img = cv2.cvtColor(g, cv2.COLOR_GRAY2BGR)
        previews.append(img)
    scale = min(1.0, 1100 / previews[0].shape[1])
    st = dict(i=0, k=1, marks={}, msg="")         # marks: k -> (shot, u, v)

    def on_mouse(ev, x, y, *_):
        if ev != cv2.EVENT_LBUTTONDOWN:
            return
        u, v = x / scale, y / scale
        try:
            shots[st["i"]].point(u, v)
            st["marks"][st["k"]] = (st["i"], u, v)
            st["msg"] = f"touch {st['k']}: shot {st['i']} ({u:.0f},{v:.0f}) OK"
        except RuntimeError as e:
            st["msg"] = "no stable depth here, click inside the surface"
            print("   ", e)

    win = "marks: n/p shot, 1-4 touch, click = mark centre, Enter = done, Esc = quit"
    cv2.namedWindow(win)
    cv2.setMouseCallback(win, on_mouse)
    while True:
        img = cv2.resize(previews[st["i"]], None, fx=scale, fy=scale)
        for k, (i, u, v) in st["marks"].items():
            if i == st["i"]:
                cv2.circle(img, (int(u * scale), int(v * scale)), 9, (0, 255, 0), 2)
                cv2.putText(img, str(k), (int(u * scale) + 10, int(v * scale) - 10), cv2.FONT_HERSHEY_SIMPLEX,
                            0.8, (0, 255, 0), 2)
                z = previews[i][max(0, int(v) - 30):int(v) + 30, max(0, int(u) - 30):int(u) + 30]
                if z.size:
                    z = cv2.resize(z, (180, 180), interpolation=cv2.INTER_NEAREST)
                    cv2.drawMarker(z, (90, 90), (0, 255, 0), cv2.MARKER_CROSS, 20, 1)
                    img[10:190, img.shape[1] - 190:img.shape[1] - 10] = z
        have = " ".join(f"{k}" for k in sorted(st["marks"]))
        cv2.putText(img, f"shot {st['i']}/{len(shots) - 1}  touch {st['k']}  marked: [{have}]  {st['msg']}",
                    (10, img.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
        cv2.imshow(win, img)
        key = cv2.waitKey(30) & 0xFF
        if key == 27:
            cv2.destroyAllWindows()
            return None
        if key in (13, 10):
            if st["marks"]:
                break
            st["msg"] = "mark at least one touch (best: 1)"
        if key == ord("n"):
            st["i"] = (st["i"] + 1) % len(shots)
        if key == ord("p"):
            st["i"] = (st["i"] - 1) % len(shots)
        if ord("1") <= key <= ord("4"):
            k = key - ord("0")
            if k <= len(corners) and corners[k - 1] is not None:
                st["k"] = k
            else:
                st["msg"] = f"no touch {k} in this UCS"
    cv2.destroyAllWindows()
    for _ in range(3):
        cv2.waitKey(1)
    return st["marks"]


def offset_from_marks(shots, corners, marks):
    """Вектор кончик-фланец в осях UCS: точка метки по камере минус касание. По одной метке -- он и есть."""
    offs = {k: shots[i].point(u, v) - np.asarray(corners[k - 1]) for k, (i, u, v) in marks.items()}
    anchor_k = 1 if 1 in offs else min(offs)
    off = offs[anchor_k].copy()
    if len(offs) > 1:
        lat = np.array([o[:2] for o in offs.values()])
        off[:2] = lat.mean(0)
        spread = float(np.max(np.linalg.norm(lat - lat.mean(0), axis=1)))
        print(f"  меток {len(offs)}: сдвиг кончика в плоскости по меткам расходится до {spread:.2f} мм "
              f"({'норма' if spread < 1.5 else 'МНОГО -- проверьте клики и hand-eye'})")
    print("  вектор касание->точка метки по камере (оси UCS): " + ", ".join(f"{v:+.1f}" for v in off) + " мм")
    return off, marks[anchor_k][0], anchor_k


def stitch(H, anchor):
    """Сдвиг по Z для каждого кадра, чтобы перекрытия совпали. Кадр anchor -- 0 (к нему привязана метка)."""
    K = len(H)
    rows, rhs, w = [], [], []
    pairs = []
    for i in range(K):
        for j in range(i + 1, K):
            both = np.isfinite(H[i]) & np.isfinite(H[j])
            n = int(both.sum())
            if n < 5:
                continue
            d = float(np.median(H[j][both] - H[i][both]))
            pairs.append((i, j, n, d))
            r = np.zeros(K)
            r[i], r[j] = 1, -1          # dz_i - dz_j = H_j - H_i
            rows.append(r * math.sqrt(n))
            rhs.append(d * math.sqrt(n))
    r = np.zeros(K)
    r[anchor] = 1e3
    rows.append(r)
    rhs.append(0.0)
    dz = np.linalg.lstsq(np.array(rows), np.array(rhs), rcond=None)[0] if pairs else np.zeros(K)
    alone = [k for k in range(K) if not any(k in p[:2] for p in pairs)]
    before = [abs(p[3]) for p in pairs]
    after = [abs(p[3] - (dz[p[0]] - dz[p[1]])) for p in pairs]
    return dz, pairs, before, after, alone


def solve(folder, args, corners, lo, hi, prog_box, ucs_pose, rpy, ucs_name):
    shots = load_shots(folder, ucs_pose if args.recalib else None)
    if args.recalib:
        print("  кадры переложены по текущей калибровке камеры (calib/hand_eye.json)")
    if not shots:
        raise SystemExit("В папке нет кадров")
    print(f"\nКадров: {len(shots)}.")
    offset = None if args.click else tip_load(ucs_pose, rpy)
    marks, anchor = {}, 0
    if offset is not None:
        print("  смещение фрезы от камеры -- из " + os.path.relpath(TIP_FILE, REPO) + " (кликов не нужно; "
              "Z -- по касаниям). Сняли/перевесили фрезу или камеру -- запустите с --click")
    else:
        print("  Смещение фрезы от камеры ещё не найдено (или --click). Кликните центр ЧЁТКОЙ метки касания 1 "
              "(и 2-4, где видны). Это нужно один раз на крепление фрезы и камеры.")
        marks_file = os.path.join(folder, "marks.json")
        if os.path.isfile(marks_file) and input("  взять метки из прошлого раза? Enter -- да, n -- кликнуть заново: ").strip().lower() != "n":
            marks = {int(k): tuple(v) for k, v in json.load(open(marks_file)).items()}
        if not marks:
            marks = pick_marks(shots, corners)
            if not marks:
                print("метки не заданы -- карта не строится")
                return
            json.dump({str(k): v for k, v in marks.items()}, open(marks_file, "w"))
        offset, anchor, _ = offset_from_marks(shots, corners, marks)
        if input("  Сохранить это смещение для следующих сканов? Только если метка была чёткой и клик точный. "
                 "«да» -- сохранить: ").strip().lower() == "да":
            tip_save(offset, ucs_pose, rpy, dict(ucs=ucs_name, scan=os.path.relpath(folder, REPO),
                                                marks={str(k): v for k, v in marks.items()}))

    xs = np.arange(lo[0], hi[0] + 1e-6, args.step)
    ys = np.arange(lo[1], hi[1] + 1e-6, args.step)
    H = [sample_heights(s, xs, ys, offset, args.maxz) if not s.blocked else np.full((len(ys), len(xs)), np.nan)
         for s in shots]
    dz, pairs, before, after, alone = stitch(H, anchor)
    print(f"  перекрытий: {len(pairs)}; расхождение кадров по Z: до выравнивания медиана "
          f"{np.median(before) if before else 0:.2f}, макс {max(before) if before else 0:.2f} мм; "
          f"после -- медиана {np.median(after) if after else 0:.2f}, макс {max(after) if after else 0:.2f} мм")
    print("  поправки кадров по Z, мм: " + " ".join(f"{v:+.2f}" for v in dz))
    if alone:
        print(f"  кадры без перекрытия (не выровнены): {alone}")
    if np.max(np.abs(dz)) > MAX_SEAM_MM:
        print(f"  ВНИМАНИЕ: поправка больше {MAX_SEAM_MM} мм -- кадры плохо сходятся (hand-eye? засвет? рука сдвинулась?)")
    stack = np.stack([h + d for h, d in zip(H, dz)])
    with np.errstate(all="ignore"):
        Z = np.nanmedian(stack, axis=0)
        cnt = np.isfinite(stack).sum(0)
        spread = np.nanmax(stack, axis=0) - np.nanmin(stack, axis=0)
    Z, dropped = despeckle(Z)
    if dropped:
        print(f"  выброшено одиночных узлов-выбросов: {dropped}")
    pin = (xs[:, None] >= prog_box[0][0]) & (xs[:, None] <= prog_box[1][0])
    pin = pin.T & ((ys[:, None] >= prog_box[0][1]) & (ys[:, None] <= prog_box[1][1]))
    cover = float(np.isfinite(Z[pin]).mean() * 100) if pin.any() else 0.0
    print(f"  карта {len(xs)}×{len(ys)} узлов через {args.step} мм; покрыта область программы на {cover:.1f}%; "
          f"узел видели в среднем {np.mean(cnt[cnt > 0]):.1f} кадров; разброс кадров в узле: медиана "
          f"{np.nanmedian(spread[cnt > 1]):.2f} мм")
    print(f"  Z карты до подгонки (от плоскости UCS): {np.nanmin(Z):+.2f} ... {np.nanmax(Z):+.2f} мм")

    # --- карта на касания: расхождения в касаниях -> поправочная плоскость a + b*x + c*y ---
    pts = []
    for k, c in enumerate(corners, 1):
        if c is None:
            continue
        z, dist = map_at(Z, xs, ys, c[0], c[1], args.step)
        pts.append(dict(touch=k, xy=[round(c[0], 1), round(c[1], 1)], touch_z=round(c[2], 3),
                        map_z=None if z is None else round(z, 3), dist=dist,
                        raw=None if z is None else round(z - c[2], 3)))
    have = [p for p in pts if p["raw"] is not None]
    print("\n  Расхождение карты с касаниями ДО подгонки:")
    for p in pts:
        print(f"    касание {p['touch']}: XY {p['xy'][0]:7.1f} {p['xy'][1]:7.1f}  " +
              (f"{p['raw']:+.2f} мм" + (f" (ближайшие данные в {p['dist']:.0f} мм)" if p["dist"] else "")
               if p["raw"] is not None else "-- нет данных рядом (засвет/кромка/вне кадров)"))
    plane = np.zeros(3)
    if args.no_fit or not have:
        if not args.no_fit:
            print("  подгонка невозможна: ни у одного касания нет данных -- Z карты не привязан к фрезе!")
    elif len(have) == 1:
        plane = fit_plane(have)
        print(f"  Подгонка по 1 касанию: только сдвиг {plane[0]:+.2f} мм, наклон не исправлен и не проверен. "
              "Нужны данные у 3-4 касаний")
    else:
        plane = fit_plane(have)
        tilt = math.degrees(math.atan(math.hypot(plane[1], plane[2])))
        print(f"  Подгонка по {len(have)} касаниям: сдвиг {plane[0]:+.2f} мм, наклон {tilt:.2f}° "
              f"({'только вдоль линии касаний -- поперёк не определён' if len(have) == 2 else 'плоскость'})")
        print("  Проверка «по очереди» (подгонка без этого касания, сравнение с ним):")
        for p in have:
            others = [q for q in have if q is not p]
            pl = fit_plane(others)
            pred = pl[0] + pl[1] * p["xy"][0] + pl[2] * p["xy"][1]
            p["loo"] = round(p["raw"] - pred, 3)
            print(f"    касание {p['touch']}: {p['loo']:+.2f} мм" +
                  ("  (по 1 касанию -- только сдвиг, наклон не учтён)" if len(others) == 1 else ""))
        loo = [abs(p["loo"]) for p in have if "loo" in p]
        if len(have) == 3:
            print("  ИТОГ: по 3 касаниям плоскость проходит через них точно, а «по очереди» -- подгонка по 2 точкам "
                  "без наклона поперёк, это НЕ ошибка карты. Честная проверка -- от 4 касаний с данными")
        elif len(have) >= 4:
            print(f"  ИТОГ: честная ошибка карты на касаниях макс {max(loo):.2f} мм "
                  f"({'годится для пробы резки' if max(loo) <= 0.5 else 'больше 0.5 мм -- для фрезы пока грубо'})")
        else:
            print("  ИТОГ: касаний с данными всего 2 -- честной проверки нет. Нужны данные у 3-4 касаний")
    X, Y = np.meshgrid(xs, ys)
    Zfit = Z - (plane[0] + plane[1] * X + plane[2] * Y)
    for p in pts:
        if p["raw"] is not None:
            p["fit"] = round(p["raw"] - (plane[0] + plane[1] * p["xy"][0] + plane[2] * p["xy"][1]), 3)
    if np.isfinite(Zfit).any():
        print(f"  Z карты после подгонки: {np.nanmin(Zfit):+.2f} ... {np.nanmax(Zfit):+.2f} мм")

    np.savez_compressed(os.path.join(folder, "map.npz"), x=xs, y=ys, z=Zfit, z_raw=Z, count=cnt, spread=spread,
                        offset=offset, dz=dz, plane=plane)
    json.dump(dict(step=args.step, area=[lo.tolist(), hi.tolist()], program=[np.asarray(b).tolist() for b in prog_box],
                   offset=offset.tolist(), anchor_shot=anchor, marks={str(k): v for k, v in marks.items()},
                   dz=dz.tolist(), pairs=pairs, cover_pct=cover, plane=plane.tolist(), touches=pts),
              open(os.path.join(folder, "report.json"), "w"), ensure_ascii=False, indent=1)
    picture(folder, xs, ys, Z, prog_box, pts, "map_raw.png", "raw")
    picture(folder, xs, ys, Zfit, prog_box, pts, "map.png", "loo" if not args.no_fit and len(have) >= 2 else "fit")


def despeckle(Z, jump=2.0):
    """Узел, у которого мало соседей с данными (засвет вокруг) или который отличается от медианы 5x5 больше jump мм,
    -- выброс (блик, край кадра). -> (Z без них, сколько выброшено)."""
    ny, nx = Z.shape
    out = Z.copy()
    n = 0
    for j, i in zip(*np.nonzero(np.isfinite(Z))):
        win = Z[max(0, j - 2):j + 3, max(0, i - 2):i + 3]
        good = np.isfinite(win)
        if good.sum() < 6 or abs(Z[j, i] - np.nanmedian(win)) > jump:
            out[j, i] = np.nan
            n += 1
    return out, n


def map_at(Z, xs, ys, x, y, step, reach=2):
    """Z карты у точки: узел, иначе медиана ближайшего кольца с данными (до reach узлов = 10 мм). -> (z, мм)."""
    i, j = int(round((x - xs[0]) / step)), int(round((y - ys[0]) / step))
    for r in range(reach + 1):
        win = Z[max(0, j - r):max(0, j + r + 1), max(0, i - r):max(0, i + r + 1)]
        if win.size and np.isfinite(win).any():
            return float(np.nanmedian(win)), r * step
    return None, None


def fit_plane(pts):
    """a + b*x + c*y по расхождениям; при 1-2 точках lstsq даёт минимальный наклон (поперёк -- ноль)."""
    A = np.array([[1.0, p["xy"][0], p["xy"][1]] for p in pts])
    r = np.array([p["raw"] for p in pts])
    if len(pts) == 1:
        return np.array([r[0], 0.0, 0.0])
    c = np.mean(A[:, 1:], axis=0)
    sol = np.linalg.lstsq(A - np.r_[0, c], r, rcond=None)[0]   # центрирование: наклон не тянет сдвиг
    return np.array([sol[0] - sol[1] * c[0] - sol[2] * c[1], sol[1], sol[2]])


def sample_heights(shot, xs, ys, offset, maxz):
    """Как Shot.sample фрезеровщика, но без его предела ±6 мм (наклон до подгонки его превышает)."""
    v, u = np.nonzero(shot.depth > 0)
    x, y, z = (shot._project(u, v, shot.depth[v, u]) - offset).T
    nx, ny = len(xs), len(ys)
    dx, dy = xs[1] - xs[0], ys[1] - ys[0]
    i, j = np.rint((x - xs[0]) / dx).astype(int), np.rint((y - ys[0]) / dy).astype(int)
    r = min(2.5, .45 * dx, .45 * dy)
    dist2 = (x - xs[0] - i * dx) ** 2 + (y - ys[0] - j * dy) ** 2
    ok = (i >= 0) & (j >= 0) & (i < nx) & (j < ny) & (dist2 < r * r)
    ids, heights = (j * nx + i)[ok], z[ok]
    order = np.argsort(ids)
    keys, pos, counts = np.unique(ids[order], return_index=True, return_counts=True)
    result = np.full(nx * ny, np.nan)
    for key, start, count in zip(keys, pos, counts):
        if count < 10:
            continue
        idx = order[start:start + count]
        lo, med, hi = np.percentile(heights[idx], [10, 50, 90])
        if abs(med) <= maxz and hi - lo <= 1.2:
            result[key] = med
    return result.reshape(ny, nx)


def picture(folder, xs, ys, Z, prog_box, pts, name, label):
    import cv2
    s = max(2, int(700 / max(len(xs), len(ys))))
    lim = max(0.5, float(np.nanmax(np.abs(Z))) if np.isfinite(Z).any() else 1.0)
    norm = np.clip((np.nan_to_num(Z, nan=0) / lim + 1) * 127.5, 0, 255).astype(np.uint8)
    img = cv2.applyColorMap(norm, cv2.COLORMAP_JET)
    img[~np.isfinite(Z)] = (90, 90, 90)
    img = cv2.resize(img[::-1], (len(xs) * s, len(ys) * s), interpolation=cv2.INTER_NEAREST)   # +Y вверх
    H = img.shape[0]

    def px(x, y):
        return int((x - xs[0]) / (xs[1] - xs[0]) * s + s / 2), int(H - ((y - ys[0]) / (ys[1] - ys[0]) * s + s / 2))

    cv2.rectangle(img, px(*prog_box[0]), px(*prog_box[1]), (255, 255, 255), 1)
    for p in pts:
        q = px(*p["xy"])
        v = p.get(label) if label in p else p.get("raw")
        cv2.circle(img, q, 6, (0, 0, 0), 2)
        txt = f"{p['touch']}: {v:+.2f}" if v is not None else f"{p['touch']}: -"
        cv2.putText(img, txt, (q[0] + 8, q[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 2)
        cv2.putText(img, txt, (q[0] + 8, q[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    what = "after fit, touch = leave-one-out error" if label == "loo" else "no fit, touch = map - touch"
    bar = np.zeros((40, img.shape[1], 3), np.uint8)
    cv2.putText(bar, f"Z {-lim:+.2f} (blue) .. {lim:+.2f} (red) mm, grey = no data, box = program; {what}",
                (6, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1)
    out = os.path.join(folder, name)
    cv2.imwrite(out, np.vstack([img, bar]))
    print("  картинка:", os.path.relpath(out, REPO))


# --- съёмка целиком -----------------------------------------------------------------------------------

def scan(args, ucs_name, ucs_pose, corners, rpy, lo, hi, path, prog_mid=None):
    PT = robot()
    cps = PT.cps
    n = cps.HRIF_Connect(PT.BOX, PT.HOST, 10003)
    if n != 0:
        raise SystemExit(f"НЕТ СВЯЗИ с контроллером {PT.HOST} (код {n}). Фрезеровщик закрыт?")
    folder = os.path.join(OUT, time.strftime("%Y%m%d_%H%M%S"))
    try:
        code, txt = PT.fsm()
        if code != STANDBY:
            raise SystemExit(f"робот не готов: состояние {code} {txt}")
        for nm, fn in (("TCP", cps.HRIF_ReadCurTCP), ("UCS", cps.HRIF_ReadCurUCS)):
            v = [float(x) for x in PT.call(fn, PT.BOX, PT.RBT, what=nm)[:6]]
            if not np.allclose(v, 0, atol=1e-3):
                raise SystemExit(f"на контроллере ненулевой {nm} {v} -- нужен нулевой (как во фрезеровщике)")
        j0 = PT.joints()
        p0 = fk(PT, j0)
        turn = U.axis_angle_deg(p0, (0, 0, 0, *rpy))
        print(f"UCS «{ucs_name}». Поза фланца {PT.fmt(p0)}; поворот к ориентации касаний {turn:.2f}°")
        Ru = U.rot(*ucs_pose[3:6])
        tip_h = U.to_ucs(ucs_pose, p0)[2]
        tip_known = os.path.isfile(TIP_FILE) and not args.click
        if tip_known and turn <= TILT_MAX_DEG:
            if turn > ORIENT_TOL_DEG:
                print(f"камера наклонена к ориентации касаний на {turn:.1f}° -- можно: кончик фрезы во фланце известен "
                      f"({os.path.relpath(TIP_FILE, REPO)}), карта пересчитается под ориентацию фрезы из UCS")
        elif turn > ORIENT_TOL_DEG:
            if tip_known:
                print(f"наклон {turn:.1f}° больше {TILT_MAX_DEG}° -- уменьшите (камера должна видеть деталь)")
            print(f"ориентация отличается от касаний UCS на {turn:.2f}° (сейчас RX RY RZ {p0[3]:.2f} {p0[4]:.2f} "
                  f"{p0[5]:.2f}, при касаниях {rpy[0]:.2f} {rpy[1]:.2f} {rpy[2]:.2f})")
            if turn > 10 or tip_h < 60:
                raise SystemExit("поворот больше 10° или фланец ближе 60 мм к детали -- верните ориентацию сами "
                                 "(фрезеровщик / пульт) и запустите снова")
            print("  Фланец можно повернуть НА МЕСТЕ (позиция та же). Кончик фрезы сместится на несколько мм -- "
                  "проверьте, что у фрезы свободно.")
            if input("  Повернуть к ориентации касаний? «да» -- повернуть: ").strip().lower() != "да":
                raise SystemExit("отмена (руку не двигали)")
            p0 = move_and_wait(PT, [*p0[:3], *rpy], PT.joints(), 10.0, 50.0)
            j0 = PT.joints()
            turn = U.axis_angle_deg(p0, (0, 0, 0, *rpy))
            print(f"  повернул: отличие {turn:.2f}°")
            if turn > ORIENT_TOL_DEG:
                raise SystemExit("ориентация так и не совпала -- СТОП")
            tip_h = U.to_ucs(ucs_pose, p0)[2]
        print(f"фланец над плоскостью UCS: {tip_h:+.1f} мм (касания были на 0)")
        if tip_h < 40:
            raise SystemExit("фланец ближе 40 мм к плоскости касаний -- поднимите руку (+Z детали) и запустите снова")

        print("\nКадр 0 (здесь)...")
        s0 = shoot(ucs_pose, p0)
        print("  ", s0.info, ("-- " + s0.blocked) if s0.blocked else "")
        fp = footprint(s0)
        good = float(np.count_nonzero(s0.depth)) / s0.depth.size
        if not s0.blocked and fp is not None and good < 0.35:
            print(f"   МАЛО ГЛУБИНЫ в кадре 0 ({good:.0%}): засвет. Наклоните камеру на 10-15° и/или отведите до "
                  "250-270 мм -- рука пока не двигалась")
            if input("   Всё равно снимать? «да» -- снимать: ").strip().lower() != "да":
                raise SystemExit("отмена (руку не двигали)")
        if s0.blocked or fp is None:
            raise SystemExit("в кадре 0 нет глубины: камера ближе (18-28 см), под углом от блика, и снова")
        size = fp[1] - fp[0]
        dist = float(np.median(s0.depth[s0.depth > 0]))
        print(f"   кадр видит деталь {size[0]:.0f} × {size[1]:.0f} мм (оси UCS), центр {np.mean(fp, 0).round(1).tolist()}; "
              f"камера в ~{dist:.0f} мм от детали" + ("  -- ДАЛЕКО, глубина ненадёжна (нужно 180-280)" if dist > 300 else ""))
        os.makedirs(folder, exist_ok=True)
        save_shot(folder, 0, s0, p0)
        c0 = np.mean(fp, axis=0)

        centers, size, step = plan(lo, hi, fp, args.overlap, None if args.whole else path)
        if len(centers) > MAX_SHOTS:
            raise SystemExit(f"нужно {len(centers)} кадров (> {MAX_SHOTS}). Отъедьте камерой дальше или уменьшите область")
        targets, bad, seed = [], [], j0
        for c in centers:
            d = Ru @ np.array([c[0] - c0[0], c[1] - c0[1], 0.0])
            t = [*(np.asarray(p0[:3]) + d).tolist(), *p0[3:6]]
            try:
                q = ik(PT, t, seed)
            except RuntimeError as e:
                bad.append((c, t, str(e).split(":", 1)[-1].strip()))
                continue
            if max(abs(a - b) for a, b in zip(q, seed)) > 60:
                bad.append((c, t, "большой поворот суставов (смена решения IK)"))
                continue
            targets.append((c, t, q))
            seed = q
        mid = (np.asarray(prog_mid) if prog_mid is not None else (lo + hi) / 2)
        print(f"\nСейчас кадр смотрит в ({c0[0]:.0f}, {c0[1]:.0f}) UCS, середина программы -- ({mid[0]:.0f}, {mid[1]:.0f}): "
              f"рука уедет до {np.max([math.dist(c, c0) for c in centers]):.0f} мм от старта")
        if bad:
            print(f"НЕДОСТИЖИМО {len(bad)} из {len(centers)} позиций:")
            for c, t, why in bad:
                print(f"   центр кадра UCS ({c[0]:6.1f}, {c[1]:6.1f}) -> фланец {PT.fmt(t, 3)}: {why}")
            print("   Позиции задаёт место программы на детали, а не старт руки: эти точки вне досягаемости руки "
                  "с этой ориентацией. Снять их можно, только если деталь (или рисунок) ниже/ближе к роботу.")
            if not targets or input("   Снимать без них (дыры в карте)? «да» -- снимать: ").strip().lower() != "да":
                print("отмена (кадр 0 сохранён, руку никуда не двигали)")
                return None
        allp = np.array([t[:3] for _, t, _ in targets] + [p0[:3]])
        print(f"\nПлан: область UCS X {lo[0]:.0f}..{hi[0]:.0f}, Y {lo[1]:.0f}..{hi[1]:.0f} мм; {len(targets)} кадров "
              f"шагом {step[0]:.0f} × {step[1]:.0f} мм (перекрытие {args.overlap:.0%}" +
              (", только над траекторией фрезы)" if not args.whole else ")"))
        print("  фланец будет ездить в базе: " + ", ".join(
            f"{a} {allp[:, i].min():.0f}..{allp[:, i].max():.0f}" for i, a in enumerate("XYZ")) +
              f" мм; по детали ±{np.ptp(allp, 0).max() / 2:.0f} мм от середины; высота над деталью не меняется")
        for k, (c, t, _) in enumerate(targets, 1):
            print(f"   {k:2d}: центр кадра UCS ({c[0]:6.1f}, {c[1]:6.1f}) -> фланец {PT.fmt(t, 3)}")
        if input("\nВсё свободно (рука, камера, фреза, провода)? Наберите «да» -- поехали: ").strip().lower() != "да":
            print("отмена (руку никуда не двигали)")
            return None
        try:
            for k, (c, t, q) in enumerate(targets, 1):
                print(f"[{k}/{len(targets)}] переезд...", end=" ", flush=True)
                p = move_and_wait(PT, t, PT.joints(), args.vel, 150.0)
                time.sleep(0.3)
                s = shoot(ucs_pose, p)
                save_shot(folder, k, s, p)
                print(s.info, ("-- " + s.blocked) if s.blocked else "")
        except KeyboardInterrupt:
            cps.HRIF_GrpStop(PT.BOX, PT.RBT)
            print("\nCtrl+C -- СТОП. Отснятое сохранено.")
        except RuntimeError as e:
            cps.HRIF_GrpStop(PT.BOX, PT.RBT)
            print("\nОШИБКА:", e, "-- СТОП. Отснятое сохранено.")
        if input("\nВернуть руку в стартовую позу? Enter -- да, n -- нет: ").strip().lower() != "n":
            move_and_wait(PT, p0, PT.joints(), args.vel, 150.0)
    finally:
        cps.HRIF_GrpStop(PT.BOX, PT.RBT)
        cps.HRIF_DisConnect(PT.BOX)
    return folder


def orient_only(ucs_arg):
    """Повернуть фланец на месте к ориентации касаний UCS (после скана с наклоном -- для касаний во фрезеровщике)."""
    name, ucs_pose, _, rpy, _ = load_ucs(ucs_arg)
    PT = robot()
    cps = PT.cps
    if cps.HRIF_Connect(PT.BOX, PT.HOST, 10003) != 0:
        raise SystemExit(f"НЕТ СВЯЗИ с контроллером {PT.HOST}. Фрезеровщик закрыт?")
    try:
        code, txt = PT.fsm()
        if code != STANDBY:
            raise SystemExit(f"робот не готов: состояние {code} {txt}")
        for nm, fn in (("TCP", cps.HRIF_ReadCurTCP), ("UCS", cps.HRIF_ReadCurUCS)):
            v = [float(x) for x in PT.call(fn, PT.BOX, PT.RBT, what=nm)[:6]]
            if not np.allclose(v, 0, atol=1e-3):
                raise SystemExit(f"на контроллере ненулевой {nm} {v}")
        p0 = flange_now(PT)
        turn = U.axis_angle_deg(p0, (0, 0, 0, *rpy))
        h = U.to_ucs(ucs_pose, p0)[2]
        print(f"UCS «{name}»: сейчас RX RY RZ {p0[3]:.2f} {p0[4]:.2f} {p0[5]:.2f}, при касаниях {rpy[0]:.2f} {rpy[1]:.2f} "
              f"{rpy[2]:.2f} -- отличие {turn:.2f}°; фланец над деталью {h:+.0f} мм")
        if turn <= 0.05:
            print("уже совпадает")
            return
        if turn > 30 or h < 60:
            raise SystemExit("поворот больше 30° или фланец ближе 60 мм к детали -- отведите руку и запустите снова")
        if input("Повернуть НА МЕСТЕ (позиция фланца та же; кончик фрезы сдвинется на "
                 f"~{127 * math.radians(turn):.0f} мм)? «да» -- повернуть: ").strip().lower() != "да":
            print("отмена")
            return
        p = move_and_wait(PT, [*p0[:3], *rpy], PT.joints(), 10.0, 50.0)
        print(f"готово: отличие {U.axis_angle_deg(p, (0, 0, 0, *rpy)):.3f}°. Закройте скрипт, запускайте фрезеровщик")
    finally:
        cps.HRIF_GrpStop(PT.BOX, PT.RBT)
        cps.HRIF_DisConnect(PT.BOX)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--program", help="имя G-code в data/milling/programs")
    ap.add_argument("--ucs", help="имя UCS из calib/milling.json (по умолчанию -- последняя)")
    ap.add_argument("--zero", help="ноль программы X,Y в UCS, мм (по умолчанию из UCS)")
    ap.add_argument("--overlap", type=float, default=0.6)
    ap.add_argument("--step", type=float, default=5.0)
    ap.add_argument("--margin", type=float, default=10.0)
    ap.add_argument("--vel", type=float, default=40.0)
    ap.add_argument("--solve", help="папка уже отснятого скана -- только пересчёт")
    ap.add_argument("--maxz", type=float, default=30.0, help="отбросить узлы дальше этого от плоскости UCS, мм")
    ap.add_argument("--no-fit", action="store_true", help="не подгонять карту плоскостью под касания")
    ap.add_argument("--click", action="store_true", help="заново найти смещение фрезы от камеры по метке")
    ap.add_argument("--recalib", action="store_true", help="с --solve: переложить кадры по текущей hand-eye")
    ap.add_argument("--orient", action="store_true", help="только повернуть фланец на месте к ориентации касаний UCS и выйти")
    ap.add_argument("--whole", action="store_true", help="снимать всю область программы, не только над траекторией")
    a = ap.parse_args()
    if a.solve:
        meta = json.load(open(os.path.join(a.solve, "scan.json"), encoding="utf-8"))
        a.program = a.program or meta["program"]
        a.ucs = a.ucs or meta["ucs"]
        a.zero = a.zero or ",".join(str(v) for v in meta["zero"][:2])
    if a.orient:
        orient_only(a.ucs)
        return
    if not a.program:
        ap.error("нужно --program <имя G-code> (список: data/milling/programs)")
    name, pose, corners, rpy, zero = load_ucs(a.ucs)
    if a.zero:
        zero = [float(v) for v in a.zero.split(",")][:2] + [0.0]
    lo, hi, prog_box, path = program_area(a.program, zero, a.margin)
    print(f"UCS «{name}», программа {a.program}, ноль {zero[:2]}: программа X {prog_box[0][0]:.1f}..{prog_box[1][0]:.1f}, "
          f"Y {prog_box[0][1]:.1f}..{prog_box[1][1]:.1f} мм (оси UCS)")
    folder = a.solve
    if not folder:
        folder = scan(a, name, pose, corners, rpy, lo, hi, path, (np.asarray(prog_box[0]) + np.asarray(prog_box[1])) / 2)
        if not folder or not os.path.isdir(folder):
            return
        json.dump(dict(ucs=name, ucs_pose=pose, program=a.program, zero=zero, overlap=a.overlap),
                  open(os.path.join(folder, "scan.json"), "w"), ensure_ascii=False, indent=1)
        print("кадры:", os.path.relpath(folder, REPO))
    solve(folder, a, corners, lo, hi, prog_box, pose, rpy, name)


if __name__ == "__main__":
    main()
