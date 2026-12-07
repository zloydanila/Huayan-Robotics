"""A whole work cycle of the station in the SIMULATION (rawshan/station/sim), without the panel: the same
commands the panel sends, one after another, and a report -- how long each step took, what the arm was sent,
when the outputs (the spray valve) switched and where, which files came out.

    .\\.venv\\Scripts\\python.exe experiments\\sim\\run_cycle.py plaster          # wall: autocal, plan, scan, map
    .\\.venv\\Scripts\\python.exe experiments\\sim\\run_cycle.py paint --scene hood  # table, part scan, spray plan,
                                                                                  # IK check, air run, paint run
Options: --scene (paint: box | hood | step | panel), --gun-rz DEG (paint: the gun turned on the flange about its
axis), --area W H (plaster: scan area, mm; default 300 x 200).

Everything goes to data/sim/ (RAWSHAN_SIM, as with apps/web/server.py --sim): the robot's data and
calibrations are not touched. Exit code 0 = the cycle went through.
"""
import argparse
import os
import sys
import time

CYCLES = ("plaster", "paint")


def _args():
    ap = argparse.ArgumentParser(description="Цикл станции в симуляции, без робота и камеры")
    ap.add_argument("cycle", choices=CYCLES)
    ap.add_argument("--scene", default="", help="покраска: box | hood | step (по умолчанию hood)")
    ap.add_argument("--gun-rz", type=float, default=None, metavar="DEG",
                    help="покраска: поворот пистолета на фланце вокруг его оси (как «Пистолет» в панели), градусы")
    ap.add_argument("--area", nargs=2, type=float, default=(300.0, 200.0), metavar=("W", "H"),
                    help="штукатурка: размер области скана, мм")
    return ap.parse_args()


class Runner:
    def __init__(self, svc):
        self.svc = svc
        self.steps = []          # (name, ok, seconds, note)
        self.failed = False

    def snap(self):
        return self.svc.snapshot()

    def msgs(self, n=3):
        return [m["text"] for m in self.snap()["messages"][-n:]]

    def wait(self, cond, timeout, step=0.2):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            self.svc.heartbeat()            # like the open page: no heartbeat = the station stops the arm
            if cond():
                return True
            time.sleep(step)
        return False

    def press(self, name, **kw):
        """Like the operator: press; the page asks to confirm a long first move -- press again."""
        self.svc.heartbeat()
        self.svc.command(name, **kw)
        t0 = time.monotonic()
        while time.monotonic() - t0 < 8.0:          # the route check before the question may take a few s
            time.sleep(0.25)
            self.svc.heartbeat()
            if self.snap().get("confirm"):
                self.svc.command(name, **kw)
                time.sleep(0.3)
                return
            if not self.idle():                      # the job started: no question
                return

    def step(self, name, fn, cond, timeout, note=lambda: ""):
        if self.failed:
            return False
        print(f"-- {name} ...", flush=True)
        t0 = time.monotonic()
        fn()
        ok = self.wait(lambda: cond() or self.refused(), timeout) and not self.refused()
        dt = time.monotonic() - t0
        text = note() if ok else " | ".join(self.msgs(4))
        self.steps.append((name, ok, dt, text))
        print(f"   {'OK' if ok else 'НЕ ВЫШЛО'} за {dt:.0f} с. {text}", flush=True)
        self.failed = not ok
        return ok

    def refused(self):
        """The station turned the last press down («Команда ... не выполнена: why»)."""
        return any("не выполнена" in m for m in self.msgs(2))

    def idle(self):
        return self.snap().get("scan") is None


def plaster(r: Runner, area):
    svc = r.svc
    arm = svc.arm
    r.step("автокалибровка осей", lambda: r.press("auto_calibrate"),
           lambda: r.idle() and svc.controller.calibration is not None, 180,
           lambda: r.msgs(1)[0])
    home = arm.read_tcp_pose().as_tuple()

    def corners():
        svc.command("corner", n=1)
        time.sleep(0.3)
        x, y = svc.wall_cal.x, svc.wall_cal.y          # right / up along the wall, as calibrated
        p = list(home)
        p[x.axis] += x.sign * area[0]
        p[y.axis] += y.sign * area[1]
        arm.move_to_pose(p, speed_mm_s=150.0)
        arm.wait_until_ready(30)
        svc.command("corner", n=2)
        time.sleep(0.3)
        arm.move_to_pose(list(home), speed_mm_s=150.0)
        arm.wait_until_ready(30)
    r.step("углы области и план скана", corners, lambda: r.snap().get("plan") is not None, 30,
           lambda: r.msgs(1)[0])
    r.step("скан стены", lambda: r.press("scan"), lambda: r.snap().get("result") is not None and r.idle(), 900,
           lambda: r.msgs(1)[0])
    if r.failed:
        return
    res = r.snap()["result"]
    run = res.get("run")
    print(f"   скан {run}: разброс стены {res.get('std_mm')} мм")
    r.step("план штукатурки + траектория (сухой прогон: проверка маршрута)",
           lambda: r.press("traj_dry", run=run, layer=5.0, width=60.0, pass_mm=10.0),
           lambda: r.idle() and "Прогон траектории завершён" in " ".join(r.msgs(3)), 900,
           lambda: " | ".join(r.msgs(2)))


def paint(r: Runner, gun_rz=None):
    import numpy as np
    from rawshan.scan.object.geometry import flange_pose_for, look_at
    svc = r.svc
    arm = svc.arm
    r.step("процесс «покраска»", lambda: svc.command("select_process", process="paint"),
           lambda: svc.process.name == "paint", 5)
    if gun_rz is not None:
        svc.command("paint_gun", rz=float(gun_rz))
        time.sleep(0.3)
    home = arm.read_tcp_pose().as_tuple()

    def table():
        # like jogging the camera ~26 cm over an empty bit of the table, then «Запомнить стол»
        arm.move_to_pose(flange_pose_for(look_at(np.array([550.0, 300.0, 260.0]), np.array([550.0, 300.0, 0.0])),
                                         svc.cam.X), speed_mm_s=150.0)
        arm.wait_until_ready(30)
        svc.command("object_table")
    r.step("запомнить стол", table, lambda: "Стол запомнен" in " ".join(r.msgs(3)), 60, lambda: r.msgs(1)[0])

    def scan():
        arm.move_to_pose(list(home), speed_mm_s=150.0)
        arm.wait_until_ready(30)
        r.press("object_scan")
    r.step("скан детали со всех сторон", scan,
           lambda: r.idle() and "Скан детали:" in " ".join(r.msgs(3)), 3600, lambda: r.msgs(1)[0])
    r.step("траектория распыления", lambda: svc.command("paint_plan"),
           lambda: r.snap()["paint"]["plan"] is not None, 600, lambda: r.msgs(1)[0])
    r.step("проверка: кинематика + корпус против детали и стола", lambda: svc.command("paint_check"),
           lambda: r.snap()["paint"]["check"] is not None, 600,
           lambda: f"итог: {r.snap()['paint']['check'].get('worst')} | " + r.msgs(1)[0])
    ik = (r.snap()["paint"].get("check") or {}).get("ik")
    if ik:                                  # the arm's own part, apart from the body against the table / part
        c = ik["counts"]
        print(f"   кинематика (IK, пределы, сингулярности): ok {c.get('ok', 0)}, жёлтых {c.get('warn', 0)}, "
              f"красных {c.get('bad', 0)}")
        for st, t in ik["issues"][:6]:
            print(f"     {'красное' if st == 'bad' else 'жёлтое'}: {t}")
    if not r.failed and r.snap()["paint"]["check"].get("worst") == "bad":
        r.steps.append(("запуск", False, 0.0, "проверка нашла красные точки -- запускать нельзя (так и на роботе)"))
        r.failed = True
        return
    svc.command("paint_speed", pct=100)
    for air, name, done in ((1, "прогон в воздухе", "Прогон в воздухе завершён"),
                            (0, "покраска (клапан)", "Покраска завершена")):
        n0 = len(arm.io_log)
        # its own message: the air run's «завершён» is still among the last ones when the paint run starts
        r.step(name, lambda: r.press("paint_run", air=air),
               lambda: r.idle() and done in " ".join(r.msgs(3)), 1800, lambda: r.msgs(1)[0])
        sw = [e for e in arm.io_log[n0:] if e[1] != "armed"]
        if sw:
            on = sum(1 for e in sw if e[3])
            print(f"   выходы: {len(sw)} переключений (открыть {on}, закрыть {len(sw) - on}); в конце клапан "
                  f"{'ОТКРЫТ' if any(arm.do.values()) else 'закрыт'}")


def main():
    args = _args()
    scene = "wall" if args.cycle == "plaster" else (args.scene or "hood")
    os.environ["RAWSHAN_SIM"] = scene       # BEFORE the package: rawshan.core.paths -> data/sim/
    from rawshan.core import paths
    from rawshan.station.service import RawshanService
    print(f"Симуляция: цикл «{args.cycle}», сцена «{scene}», данные в {paths.DATA_DIR}")
    svc = RawshanService(sim=scene)
    svc.start()
    r = Runner(svc)
    try:
        r.step("подключение", lambda: svc.command("connect"), lambda: r.snap()["status"] in ("ready", "error"), 120)
        if r.snap()["status"] != "ready":
            r.failed = True
        if args.cycle == "plaster":
            plaster(r, args.area)
        else:
            paint(r, args.gun_rz)
    finally:
        svc.shutdown()
    print("\nИтог:")
    for name, ok, dt, note in r.steps:
        print(f"  {'✓' if ok else '✗'} {name:55s} {dt:6.0f} с  {note[:140]}")
    return 1 if r.failed else 0


if __name__ == "__main__":
    sys.exit(main())
