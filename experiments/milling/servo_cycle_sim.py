"""Offline-only replay of a wall job from four contacts, at UCS zero. No robot connection."""
import argparse
import json
import math
import tempfile
import time
from pathlib import Path
from unittest.mock import patch

from rawshan.core import paths
from rawshan.hw.arm import elfin_kinematics as kin
from rawshan.hw.arm.elfin_arm import CPSClient, ElfinArm
from rawshan.processes.milling import machine as M, programs as P, ucs as U
from rawshan.station.sim import arm as sim


class Clock:
    now = 100.0
    time_ns = staticmethod(time.time_ns)
    strftime = staticmethod(time.strftime)

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class ServoTransport:
    """Parse actual SDK commands in memory. Only the four ServoEsJ commands are accepted."""

    def __init__(self, arm):
        self.arm = arm
        self.accepted = 0
        self.base = 0       # nCount at InitServoEsJ: the real controller keeps counting across sessions

    def sendAndRecv(self, cmd, result):
        fields = cmd.split(",")
        if fields[0] == "InitServoEsJ":
            # 2026-12-15 on the robot: after a finished chunk, GrpStop and Init -- 33/33, then 299/299, not 0/0
            self.base = self.accepted
        elif fields[0] == "ReadServoEsJState":
            sv = self.arm.servo
            run = 0 if not sv or sv["t0"] is None else int((sim.time.monotonic() - sv["t0"]) / sv["dt"])
            done = self.base + min(run, self.accepted - self.base)
            if not 0 <= self.accepted - done <= 5000:
                raise RuntimeError("Нарушена заполненность буфера")
            result.extend(["0", str(done), str(self.accepted)])
        elif fields[0] == "PushServoEsJ":
            size = int(fields[2])
            indices = list(map(int, fields[3:-1:7]))
            if (len(fields) != 4 + 7 * size
                    or indices != list(range(self.accepted, self.accepted + size))):
                raise RuntimeError("Неверный пакет ServoEsJ")
            self.points = [list(map(float, fields[i+1:i+7])) for i in range(3, len(fields)-1, 7)]
            self.accepted += size
        elif fields[0] != "StartServoEsJ" or not self.accepted:
            raise RuntimeError(f"Неожиданная команда {fields[0]}")
        return 0


class ReplayArm(sim.SimArm):
    def __init__(self, pose, vmax):
        super().__init__(start_pose=pose)
        self.vmax = vmax
        self.starts = []
        self.packets = self.count = 0
        # Bypass both hardware constructors. The only transport is this in-memory parser.
        self.driver = object.__new__(ElfinArm)
        self.driver.box_id = self.driver.rbt_id = 0
        self.driver.cps = object.__new__(CPSClient)
        self.transport = ServoTransport(self)
        self.driver.cps.g_clients = [self.transport]

    def read_linear_max_vel(self):
        return self.vmax or super().read_linear_max_vel()

    def servo_prepare(self):
        self.driver.servo_prepare()
        super().servo_prepare()

    def servo_can_push(self, size=1):
        ready = self.driver.servo_can_push(size)
        self.servo_state_before = self.driver.servo_state_before
        self.servo_count_verified = self.driver.servo_count_verified
        return ready

    def servo_push(self, points):
        self.driver.servo_push(points)
        super().servo_push(self.transport.points)
        self.packets += 1
        self.count += len(points)
        self.servo_log.clear()

    def servo_begin(self, dt_s, lookahead_s):
        self.driver.servo_begin(dt_s, lookahead_s)
        self.starts.append(len(self.servo["pts"]))
        super().servo_begin(dt_s, lookahead_s)


def replay(file, state, seed_j6=0, lift=0, log=print, *, auto_j6=False, period_ms=10):
    # The panel downloads /mill/api/state. Older captures only contain its machine field.
    state = state.get("machine", state)
    if (len(state.get("points", [])) != 4 or any(p is None for p in state["points"])
            or not (state.get("live") or {}).get("flange")):
        raise ValueError("Для повтора нужны четыре касания UCS и поза фланца в снимке состояния")
    clock = Clock()
    with tempfile.TemporaryDirectory() as tmp, patch.object(paths, "MILLING_DIR", tmp), \
            patch.object(M, "time", clock), patch.object(sim, "time", clock):
        points = state["points"]
        rpy = state["live"]["flange"][3:]
        arm = ReplayArm((*points[0], *rpy), state.get("lin_vmax"))
        arm.use_kinematics(kin, (0, 0, 120, 0, 60, seed_j6))
        messages = []

        def message(text, level="info"):
            messages.append(text)
            log(text)

        def tick():
            clock.sleep(0.05)
            m.tick()

        m = M.Machine(arm, message, str(Path(tmp) / "settings.json"))
        m.on_connect()
        P.save(file.name, file.read_text(encoding="utf-8"))
        m.command("program", program=file.name)
        m.command("mode", mode="servo")
        m.command("limits", **state["limits"])
        m.command("speed", pct=state["speed_pct"])

        def teach_and_check():
            for n, xyz in enumerate(points, 1):
                arm.p[:] = (*xyz, *rpy)
                arm.q = list(arm.inverse_kin(arm.p, arm.q))
                tick()
                m.command("ucs_point", n=n)
            m.command("tool_axis_from_points")
            m.command("zero_reset")
            m.command("check")
            while m._check_job:
                tick()
            if not m.check or m.check["unchecked"]:
                raise RuntimeError("Неполная проверка")
            return dict(j6=m.check["j6"], digest=m.check["digest"], counts=m.check["counts"], worst=m.check["worst"],
                        seed_j6=seed_j6, lift=lift, zero=m.zero, period_ms=period_ms,
                        calls=m.check["calls"])

        result = teach_and_check()
        if auto_j6 and result["j6"].get("best"):
            # Replay a different initial configuration before teaching. Never rotate in contact.
            original = result
            shift = original["j6"]["best"]["shift"]
            arm.p[:] = (*points[0], *rpy)
            arm.use_kinematics(kin, (0, 0, 120, 0, 60, seed_j6 + shift))
            log(f"СИМ: новый исходный оборот J6 ({shift:+d}°), повтор всех касаний и проверки")
            result = teach_and_check()
            result["original"] = original
            result["seed_j6"] = seed_j6 + shift
            current = result["j6"].get("current")
            if not current or abs(current["start"] - original["j6"]["best"]["start"]) > .1:
                raise RuntimeError("При повторе касаний модель не вышла на выбранный оборот J6")
        if result["worst"] == "bad":
            try:
                m.command("run", lift=lift, period_ms=period_ms)
            except RuntimeError as exc:
                if "красные" in str(exc) and not arm.count and not m.job:
                    return dict(result, blocked=True)
                raise
            raise AssertionError("Нет блокировки красной проверки")
        m.command("run", lift=lift, period_ms=period_ms)
        if m._confirm:
            m.command("run", lift=lift, period_ms=period_ms)
        job = m.job
        chunks = job["servo"]["chunks"]
        planned = sum(len(c["poses"]) for c in chunks)
        approach = [U.to_ucs(m.ucs, c["to"]) for c in job["cmds"] if c.get("approach")]
        start = U.to_ucs(m.ucs, job["start_pose"])
        if (len(approach) < 2 or math.dist(start[:2], approach[0][:2]) > .001
                or approach[0][2] <= start[2] or abs(approach[0][2] - approach[1][2]) > .001):
            raise AssertionError(f"Ошибка отхода от последнего касания {start} -> {approach}")
        pauses = []
        deadline = clock.now + sum(c["seconds"] + 15 for c in chunks)
        while m.job and clock.now < deadline:
            tick()
            if m.job and job["paused"]:
                pauses.append(job["pause_k"])
                m.command("resume")  # operator in this simulation only
        if (m.job or arm.faults or arm.count != planned or len(arm.starts) != len(chunks)
                or pauses != sorted(job["pauses"]) or job["servo"]["ci"] != len(chunks)
                or messages[-1] != m._done_text(job)):
            raise AssertionError(messages[-3:])
        tick()
        return dict(result, blocked=False, commands=len(job["cmds"]), samples=arm.count, packets=arm.packets,
                    starts=arm.starts, pauses=pauses, simulated_s=round(clock.now-job["t0"], 2),
                    approach=approach, final=m.snapshot()["live"]["prog"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("program", type=Path)
    parser.add_argument("--state", required=True, type=Path, help="JSON machine snapshot with four contacts")
    parser.add_argument("--seed-j6", type=float, default=0.0, help="simulated IK seed only")
    parser.add_argument("--auto-j6", action="store_true", help="repeat setup on the selected simulated winding")
    parser.add_argument("--period-ms", type=int, choices=(10, 20), default=10)
    parser.add_argument("--lift", type=float, default=0.0)
    args = parser.parse_args()
    snapshot = json.loads(args.state.read_text(encoding="utf-8-sig"))
    print(json.dumps(replay(args.program, snapshot, args.seed_j6, args.lift, auto_j6=args.auto_j6,
                            period_ms=args.period_ms), ensure_ascii=False))
