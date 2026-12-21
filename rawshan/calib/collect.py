r"""Hand-eye data collection on the robot + solving.

The script NEVER moves the arm: it only reads it (no power-on / enable, like
quicklink_probe.py). Move the arm yourself -- with the pendant (controller's own UI at
http://192.168.157.2) or by hand-guiding -- and keep the board still on the wall.

Run with the Rawshan web server STOPPED (it owns the camera), from the repo root:
    .\.venv\Scripts\python.exe rawshan\calib\collect.py
Window: color image with the found corners. Put the arm in a pose, wait until it stands
still, press SPACE -> the board pose (camera) + flange pose (controller) are stored.
15-20 poses: camera 25-30 cm from the board, tilted 15-30 deg in DIFFERENT directions
(left/right/up/down, plus some roll), board well inside the picture. Q / Esc -> solve. Pass --check-only to leave calibration unchanged.
Everything goes to data/handeye_runs/<time>/ (poses.json + pictures + the depth image of each
pose, averaged); the results to calib/hand_eye.json (camera on the flange) and
calib/color_depth.json (depth sensor vs color camera, from the same poses).

Re-solve a saved run, optionally without bad poses (numbers as printed, from 1):
    .\.venv\Scripts\python.exe rawshan\calib\collect.py --solve data\handeye_runs\<time> --drop 3,7
"""
import argparse
import json
import os
import sys
import shutil
import tempfile
import uuid
from pathlib import Path
import time
from types import SimpleNamespace

import cv2
import numpy as np

from rawshan.calib import board
from rawshan.calib import calib_color
from rawshan.calib import solve as S
from rawshan.core.paths import HANDEYE_RUNS_DIR, calib_file

HOST, PORT, BOX, RBT = "192.168.157.2", 10003, 0, 0
RUNS_DIR = HANDEYE_RUNS_DIR
RESULT_FILE = calib_file("hand_eye.json")
MIN_CORNERS = 40
MAX_ERR_PX = 0.6
STILL_MM, STILL_DEG = 0.05, 0.02     # two flange readings 0.3 s apart must agree this well
TILT_GOOD_DEG = 18.0   # a pose counts for its side only if the board is tilted this much TO THE CAMERA
TILT_NEED = 2          # ... and every side (left / right / up / down) needs this many such poses
RPY_TOL_DEG = 0.5    # our RX/RY/RZ -> R vs the controller's quaternion. The controller rounds the quaternion
                     # to 3 decimals = up to ~0.06 deg (measured 0.0647 on 2026-11-26); a WRONG angle order
                     # is off by tens of degrees -- 0.5 deg separates the two with room to spare
ZERO6 = [0.0] * 6


# --- pose conversions ---------------------------------------------------------------

def rpy_to_R(rx, ry, rz):
    """Elfin RX/RY/RZ (deg) -> rotation matrix: fixed-axis X, then Y, then Z: R = Rz @ Ry @ Rx.
    check_rpy_convention() verifies this against the controller's own conversion."""
    a, b, c = np.radians([rx, ry, rz])
    Rx = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    Ry = np.array([[np.cos(b), 0, np.sin(b)], [0, 1, 0], [-np.sin(b), 0, np.cos(b)]])
    Rz = np.array([[np.cos(c), -np.sin(c), 0], [np.sin(c), np.cos(c), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def pose_to_T(p):
    """[x, y, z (mm), rx, ry, rz (deg)] -> 4x4."""
    T = np.eye(4)
    T[:3, :3] = rpy_to_R(*p[3:6])
    T[:3, 3] = p[:3]
    return T


def R_to_quat(R):
    """Rotation matrix -> unit quaternion (w, x, y, z), w >= 0."""
    q = np.empty(4)
    tr = np.trace(R)
    if tr > 0:
        s = 2.0 * np.sqrt(tr + 1.0)
        q[:] = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * np.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k])
        q[0] = (R[k, j] - R[j, k]) / s
        q[1 + i] = 0.25 * s
        q[1 + j] = (R[j, i] + R[i, j]) / s
        q[1 + k] = (R[k, i] + R[i, k]) / s
    q /= np.linalg.norm(q)
    return q if q[0] >= 0 else -q


# --- robot reads (read-only) ----------------------------------------------------------

def _call(cps, fn, *args):
    res = []
    ret = getattr(cps, fn)(*args, res)
    if ret != 0:
        raise RuntimeError(f"{fn}: код {ret}")
    values = [float(v) for v in res]
    required = 4 if fn == "HRIF_RPY2Quaternion" else 6
    if len(values) < required or not np.isfinite(values[:required]).all():
        raise RuntimeError(f"{fn} вернул некорректные данные. Проверьте связь с контроллером")
    return values


def check_rpy_convention(cps, poses=((10, 20, 30), (-35, 15, 120), (170, -60, -45))):
    """Our rpy_to_R vs the controller's HRIF_RPY2Quaternion on a few angle sets. Returns the
    worst angle difference, deg (should be ~0). A wrong convention would silently ruin X."""
    worst = 0.0
    for rx, ry, rz in poses:
        w, x, y, z = _call(cps, "HRIF_RPY2Quaternion", BOX, rx, ry, rz)[:4]
        norm = np.linalg.norm([w, x, y, z])
        if not np.isfinite(norm) or norm < 1e-6:
            raise RuntimeError("Контроллер вернул некорректный кватернион")
        q = np.array([w, x, y, z]) / norm
        dot = abs(float(np.dot(q, R_to_quat(rpy_to_R(rx, ry, rz)))))
        worst = max(worst, float(np.degrees(2 * np.arccos(min(1.0, dot)))))
    return worst


def read_flange(cps):
    """(flange pose [6] in the robot base, joints [6]) -- forward kinematics of the actual
    joints with ZERO tool and ZERO user frame, so whatever TCP the pendant has set doesn't matter."""
    joints = _call(cps, "HRIF_ReadActJointPos", BOX, RBT)[:6]
    flange = _call(cps, "HRIF_GetForwardKin", BOX, RBT, joints, ZERO6, ZERO6)[:6]
    return flange, joints


def read_flange_still(cps):
    """read_flange() twice 0.3 s apart; None if the arm is still moving."""
    f1, _ = read_flange(cps)
    time.sleep(0.3)
    f2, joints = read_flange(cps)
    return (f2, joints) if same_pose(f1, f2) else None


def same_pose(f1, f2):
    d_mm = float(np.linalg.norm(np.subtract(f1[:3], f2[:3])))
    d_deg = S.angle_deg(rpy_to_R(*f1[3:]), rpy_to_R(*f2[3:]))
    return d_mm <= STILL_MM and d_deg <= STILL_DEG


def tilt_coverage(board_poses):
    """How many kept poses have the board tilted >= TILT_GOOD_DEG to the camera, per side
    (L/R/U/D by the board normal in the camera frame). Rotating about the camera's own axis does
    NOT tilt the board -- 2026-11-26: two runs with 'tilts' of the flange gave 2-17 deg to the
    camera, color<->depth unsolvable and hand-eye 5 mm apart between the runs."""
    cov = {"L": 0, "R": 0, "U": 0, "D": 0}
    for T in board_poses:
        n = np.asarray(T)[:3, 2]
        n = n if n[2] < 0 else -n                     # towards the camera
        if np.degrees(np.arccos(min(1.0, -n[2]))) < TILT_GOOD_DEG:
            continue
        if abs(n[0]) >= abs(n[1]):
            cov["R" if n[0] > 0 else "L"] += 1
        else:
            cov["D" if n[1] > 0 else "U"] += 1
    return cov


def depth_on_board(depth_mm, T_cam_board, ci):
    """Share of the board's middle that has depth -- rough (color pose projected with the depth
    intrinsics, the sensors are a few cm apart), enough to say "depth sees it" or not."""
    from rawshan.calib import color_depth as CD
    intr = dict(fx=ci.fx, fy=ci.fy, cx=ci.cx, cy=ci.cy)
    m = CD.board_mask(T_cam_board, np.eye(4), intr, depth_mm.shape, 0.5)
    return float((depth_mm[m] > 0).mean()) if m.any() else 0.0


def average_depth(cam, first, n=10):
    """Depth of a still arm averaged over n frames (zeros = no depth, ignored) -- for color_depth.py."""
    acc = np.zeros(first.shape, np.float64)
    cnt = np.zeros(first.shape, np.float64)
    frames = [first]
    deadline = time.monotonic() + 10
    while len(frames) < n:
        if time.monotonic() >= deadline:
            raise RuntimeError(f"Обрыв глубины Ferret, принято {len(frames)}/{n} кадров")
        f = cam.read(timeout_ms=500)
        if f is not None and f.depth_mm is not None and f.depth_mm.shape == first.shape:
            frames.append(f.depth_mm)
    for d in frames:
        ok = d > 0
        acc[ok] += d[ok]
        cnt[ok] += 1
    return np.where(cnt >= n // 2, acc / np.maximum(cnt, 1), 0).astype(np.float32)


# --- solving a run ------------------------------------------------------------------

def load_run(folder):
    with open(os.path.join(folder, "poses.json"), encoding="utf-8") as f:
        return json.load(f)


def solve_run(run, drop=()):
    """run: dict as in poses.json. drop: 1-based numbers of poses to leave out.
    Returns (X, residuals, kept numbers)."""
    excluded = set(drop)
    if not excluded.issubset(range(1, len(run["poses"]) + 1)):
        raise ValueError("Проверьте номера исключённых поз")
    keep = [i for i in range(len(run["poses"])) if i + 1 not in excluded]
    F = [pose_to_T(run["poses"][i]["flange"]) for i in keep]
    C = [np.array(run["poses"][i]["T_cam_board"]) for i in keep]
    X = S.solve(F, C)
    return X, S.residuals(X, F, C), [i + 1 for i in keep]


def rotation_spread_deg(flange_Ts):
    """Spread of the flange orientations, deg, per principal axis (smallest last)."""
    rv = np.array([S.log_rot(flange_Ts[0][:3, :3].T @ F[:3, :3]) for F in flange_Ts]) * 180 / np.pi
    return np.linalg.svd(rv - rv.mean(axis=0), compute_uv=False) / np.sqrt(len(rv))


def report(X, res, numbers, flange_Ts=None):
    if flange_Ts is not None:
        sp = rotation_spread_deg(flange_Ts)
        if sp[1] < 10.0:
            print(f"\nВНИМАНИЕ: позы мало отличаются поворотом ({sp.round(1).tolist()}° по осям, нужно >= 10 по двум): "
                  "маленький разброс ниже обманчив -- положение камеры вдоль одной оси определено плохо. "
                  "Нужны наклоны доски к камере 20-30° во все стороны.")
    t = X[:3, 3]
    print(f"\nКамера на фланце (T_flange_cam): сдвиг X={t[0]:.1f} Y={t[1]:.1f} Z={t[2]:.1f} мм, "
          f"{np.linalg.norm(t):.1f} мм от центра фланца")
    print("поворот:\n" + np.array2string(X[:3, :3], precision=4, suppress_small=True))
    print(f"\nПроверка (доска в базе робота по каждой позе): разброс в среднем {res['mean_mm']:.2f} мм / "
          f"{res['mean_deg']:.2f}°, худший {res['max_mm']:.2f} мм / {res['max_deg']:.2f}°")
    order = np.argsort(res["per_pose_mm"])[::-1][:3]
    print("худшие позы: " + ", ".join(f"№{numbers[i]}: {res['per_pose_mm'][i]:.2f} мм / "
                                       f"{res['per_pose_deg'][i]:.2f}°" for i in order))


# --- live collection ----------------------------------------------------------------

def collect():
    import rawshan.hw.arm  # noqa: F401  (puts vendor/elfin-sdk on sys.path for CPS)
    from CPS import CPSClient
    from rawshan.hw.camera.ferret_camera import FerretCamera

    if not os.path.exists(calib_color.OUT_FILE):
        sys.exit("Нет color_intrinsics.json -- сначала calib_color.py")
    K, dist = calib_color.load()

    cps = CPSClient()
    if cps.HRIF_Connect(BOX, HOST, PORT) != 0:
        sys.exit(f"Не удалось подключиться к контроллеру {HOST}:{PORT}")
    cam = None
    run = dict(created=time.strftime("%Y-%m-%d %H:%M:%S"), camera="color", K=K.tolist(), dist=dist.tolist(),
               board=dict(squares=list(board.SQUARES), square_mm=board.SQUARE_MM, marker_mm=board.MARKER_MM),
               poses=[])
    folder = os.path.join(RUNS_DIR, time.strftime("%Y%m%d_%H%M%S"))
    try:
        worst = check_rpy_convention(cps)
        print(f"Проверка углов Эйлера против контроллера: расхождение {worst:.4f}°")
        if worst > RPY_TOL_DEG:
            sys.exit("Порядок углов RX/RY/RZ не совпал с контроллером -- калибровка была бы неверной. Стоп.")
        tcp = _call(cps, "HRIF_ReadCurTCP", BOX, RBT)[:6]
        joints = _call(cps, "HRIF_ReadActJointPos", BOX, RBT)[:6]
        fk_tcp = _call(cps, "HRIF_GetForwardKin", BOX, RBT, joints, tcp, ZERO6)[:6]
        act_tcp = _call(cps, "HRIF_ReadActTcpPos", BOX, RBT)[:6]
        print(f"TCP на пульте: {np.round(tcp, 2).tolist()}")
        print(f"Проверка кинематики: FK(TCP) vs ReadActTcpPos -- расхождение "
              f"{np.linalg.norm(np.subtract(fk_tcp[:3], act_tcp[:3])):.3f} мм")
        run["tcp_on_pendant"] = tcp

        os.makedirs(folder, exist_ok=False)
        cam = FerretCamera()
        ci = cam.intrinsics
        run["depth_intrinsics"] = dict(fx=ci.fx, fy=ci.fy, cx=ci.cx, cy=ci.cy, width=ci.width, height=ci.height)
        win = "hand-eye: SPACE = keep pose, Q = finish"
        msg, msg_t = "", 0.0
        last_frame = time.monotonic()
        while True:
            f = cam.read(timeout_ms=500)
            if f is None:
                if time.monotonic() - last_frame > 10:
                    sys.exit("Нет совместных кадров цвета и глубины за 10 с. Калибровки не изменены")
                if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                    break
                continue
            last_frame = time.monotonic()
            gray = cv2.cvtColor(f.color_bgr, cv2.COLOR_BGR2GRAY)
            r = board.detect(gray, K, dist)
            show = f.color_bgr.copy()
            if r is not None:
                cv2.drawFrameAxes(show, K, dist, cv2.Rodrigues(r[0][:3, :3])[0], r[0][:3, 3], 40)
            info = "доска не найдена" if r is None else f"углов {r[1]}, ошибка {r[2]:.2f} px"
            cv2.putText(show, f"{'board: ' + ('-' if r is None else f'{r[1]} corners, {r[2]:.2f} px')}"
                        f"   kept {len(run['poses'])}", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)
            if r is not None:
                # depth sees the board? (the depth sensor gives nothing beyond ~33 cm in our setting --
                # 2026-11-26: 8 of 18 poses at 34-48 cm had no depth, color<->depth could not be solved)
                share = depth_on_board(f.depth_mm, r[0], ci)
                ok_d = share >= 0.5
                tilt = float(np.degrees(np.arccos(min(1.0, abs(r[0][2, 2])))))
                cv2.putText(show, f"depth on board {share * 100:.0f}% {'OK' if ok_d else '- move closer (< 32 cm)'}"
                            f"   dist {r[0][2, 3] / 10:.0f} cm   tilt {tilt:.0f} deg", (20, 120),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 220, 0) if ok_d else (0, 0, 255), 2)
            cov = tilt_coverage([np.array(p["T_cam_board"]) for p in run["poses"]])
            done = all(v >= TILT_NEED for v in cov.values())
            cv2.putText(show, f"tilts >= {TILT_GOOD_DEG:.0f} deg kept: " + "  ".join(f"{k} {v}" for k, v in cov.items())
                        + ("   ENOUGH" if done else f"   (need {TILT_NEED} each)"), (20, 160),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 220, 0) if done else (0, 200, 255), 2)
            if msg and time.time() - msg_t < 3:
                cv2.putText(show, msg, (20, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 128, 255), 2)
            cv2.imshow(win, show)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key != ord(" "):
                continue
            if r is None or r[1] < MIN_CORNERS or r[2] > MAX_ERR_PX:
                print(f"не сохранено: {info} (нужно >= {MIN_CORNERS} углов и <= {MAX_ERR_PX} px)")
                msg, msg_t = "not kept: board", time.time()
                continue
            still = read_flange_still(cps)
            if still is None:
                print("не сохранено: рука ещё движется")
                msg, msg_t = "not kept: arm moving", time.time()
                continue
            # the frame used must be taken AFTER the arm stopped: grab a fresh one
            f2 = cam.read(timeout_ms=500)
            r2 = None if f2 is None else board.detect(cv2.cvtColor(f2.color_bgr, cv2.COLOR_BGR2GRAY), K, dist)
            if r2 is None or r2[1] < MIN_CORNERS or r2[2] > MAX_ERR_PX:
                print("не сохранено: на свежем кадре доска хуже -- повторите")
                continue
            flange, joints = still
            try:
                depth = average_depth(cam, f2.depth_mm)
            except RuntimeError as e:
                print("Поза не сохранена.", e)
                continue
            share = depth_on_board(depth, r2[0], ci)
            if share < .5:
                print(f"Поза не сохранена. Глубина на доске {share * 100:.0f}%, требуется хотя бы 50%")
                msg, msg_t = "not kept: depth < 50%", time.time()
                continue
            last = read_flange_still(cps)
            if last is None or not same_pose(flange, last[0]):
                print("Поза изменилась во время съёмки. Замер отброшен")
                continue
            n = len(run["poses"]) + 1
            cv2.imwrite(os.path.join(folder, f"pose_{n:02d}.png"), f2.color_bgr)
            np.save(os.path.join(folder, f"pose_{n:02d}_depth.npy"), depth)
            run["poses"].append(dict(flange=flange, joints=joints, T_cam_board=r2[0].tolist(),
                                     corners=r2[1], err_px=r2[2]))
            with open(os.path.join(folder, "poses.json"), "w", encoding="utf-8") as fp:
                json.dump(run, fp, indent=1, ensure_ascii=False)
            print(f"поза {n}: углов {r2[1]}, ошибка {r2[2]:.2f} px, фланец "
                  f"{np.round(flange[:3], 1).tolist()} мм {np.round(flange[3:], 1).tolist()}°, глубина на доске "
                  f"{share * 100:.0f}%")
            msg, msg_t = f"pose {n} kept", time.time()
    finally:
        if cam is not None:
            cam.stop()
        cv2.destroyAllWindows()
        cps.HRIF_DisConnect(BOX)

    print(f"\nСохранено поз: {len(run['poses'])} -> {folder}")
    if not run["poses"]:
        sys.exit("Нет принятых поз. Калибровки не изменены")
    return folder


def save_pair(folder, X, res, count, T, depth_result):
    """Stage both files first. Restore originals on write errors, reject mixed pairs on load."""
    from rawshan.calib import color_depth as CD
    targets = [Path(RESULT_FILE), Path(CD.RESULT_FILE)]
    backup = Path(tempfile.mkdtemp(prefix="before_", dir=folder))
    pair_id = uuid.uuid4().hex
    with tempfile.TemporaryDirectory(dir=targets[0].parent) as tmp:
        staged = [Path(tmp) / p.name for p in targets]
        S.save(staged[0], X, res, count)
        CD.save(T, depth_result, path=staged[1])
        for p, src in zip(targets, staged):
            data = json.loads(src.read_text(encoding="utf-8"))
            data["pair_id"] = pair_id
            src.write_text(json.dumps(data, indent=2, allow_nan=False), encoding="utf-8")
            if p.exists():
                shutil.copy2(p, backup / p.name)
        replaced = []
        try:
            for src, dst in zip(staged, targets):
                os.replace(src, dst)
                replaced.append(dst)
        except OSError:
            for dst in replaced:
                old = backup / dst.name
                if old.exists():
                    rollback = Path(tmp) / dst.name
                    shutil.copy2(old, rollback)
                    os.replace(rollback, dst)
                else:
                    dst.unlink()
            raise
    print(f"Сохранены обе привязки. Предыдущие файлы в {backup}")
    print("Для скана Z заново измерьте кончик фрезы через experiments.milling.ferret_tip")


def solve_and_save(folder, drop=(), *, check_only=False):
    run = load_run(folder)
    try:
        X, res, numbers = solve_run(run, drop)
    except ValueError as e:
        sys.exit(f"Не решается: {e}")
    report(X, res, numbers, [pose_to_T(run["poses"][i - 1]["flange"]) for i in numbers])
    from rawshan.calib import color_depth as CD
    try:
        T, r = CD.solve_run(folder, drop=drop)
    except (ValueError, FileNotFoundError) as e:
        sys.exit(f"Цвет и глубина не согласованы. Обе привязки оставлены без изменений. {e}")
    t = T[:3, 3]
    print(f"\nДатчик глубины относительно цветной камеры: сдвиг X={t[0]:.1f} Y={t[1]:.1f} Z={t[2]:.1f} мм, "
          f"поворот {S.angle_deg(T[:3, :3], np.eye(3)):.2f}°; по {r['n_used']} позам плоскость доски сходится "
          f"в среднем до {r['mean_mm']:.2f} мм / {r['mean_deg']:.2f}° (худшая {r['max_mm']:.2f} мм / {r['max_deg']:.2f}°)")
    poses = [run["poses"][i - 1] for i in numbers]
    cov = tilt_coverage([p["T_cam_board"] for p in poses])
    spread = rotation_spread_deg([pose_to_T(p["flange"]) for p in poses])
    if min(cov.values()) < TILT_NEED or spread[1] < 10:
        sys.exit(f"Мало разных наклонов. {cov}, нужно по {TILT_NEED} в каждую сторону и разброс "
                 "не менее 10° по двум осям. Калибровки не изменены")
    if not (np.isfinite([X, T]).all() and res["mean_mm"] < 1 and res["mean_deg"] < .3
            and r["mean_mm"] < 1 and r["mean_deg"] < .3):
        sys.exit("Слишком большой разброс. Нужны средние ошибки < 1 мм и < 0,3° в обоих расчётах. "
                 "Проверьте позы и крепление. Калибровки не изменены")
    if check_only:
        print(f"Проверка пройдена. Калибровки не изменены. Серия {folder}")
        return
    save_pair(folder, X, res, len(numbers), T, r)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check-only", action="store_true", help="расчёт без замены файлов калибровки")
    ap.add_argument("--solve", help="folder of a saved run (skip collection)")
    ap.add_argument("--drop", default="", help="pose numbers to leave out, e.g. 3,7")
    a = ap.parse_args()
    drop = [int(x) for x in a.drop.split(",") if x.strip()]
    folder = a.solve or collect()
    solve_and_save(folder, drop, check_only=a.check_only)


if __name__ == "__main__":
    main()
