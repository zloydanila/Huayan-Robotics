"""Offline-only replay of a wall job from four contacts, at UCS zero. No robot connection."""
import argparse
import json
import math
import random
import tempfile
import time
from pathlib import Path
from unittest.mock import patch

import numpy as np

from rawshan.core import paths
from rawshan.hw.arm import elfin_kinematics as kin
from rawshan.hw.arm.elfin_arm import CPSClient, ElfinArm
from rawshan.processes.milling import machine as M, programs as P, ucs as U, tuning
from rawshan.station.sim import arm as sim
from rawshan.processes.milling import trajectory_review as review
from rawshan.processes.milling.trajectory_review import transition_peaks


class Clock:
    now = 100.0
    time_ns = staticmethod(time.time_ns)
    strftime = staticmethod(time.strftime)

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class Stress:
    """Reproducible virtual delays. No sleep or modification of real transport."""
    def __init__(self, clock, profile, seed):
        self.clock, self.profile = clock, profile
        self.rng = random.Random(seed)
        self.report = dict(profile=profile, seed=seed, stalls=0, reads=0, min_buffer=None,
                           max_buffer=0, max_latency_ms=0., ik_calls=0)

    def latency(self, ik=False):
        if self.profile == "ideal":
            return
        if ik:
            self.report["ik_calls"] += 1
            ms = self.rng.uniform(13, 17) if self.profile == "slow_ik" else self.rng.uniform(1, 4)
        else:
            ms = self.rng.uniform(1, 8)
            if self.rng.random() < .01:
                ms += self.rng.uniform(40, 100)
            self.report["max_latency_ms"] = max(self.report["max_latency_ms"], round(ms, 3))
        self.clock.sleep(ms/1000)

    def observe(self, pending, running):
        r = self.report
        r["reads"] += 1
        r["max_buffer"] = max(r["max_buffer"], pending)
        if running:
            r["min_buffer"] = pending if r["min_buffer"] is None else min(r["min_buffer"], pending)


class ServoTransport:
    """Parse actual SDK commands in memory. Only the four ServoEsJ commands are accepted."""

    def __init__(self, arm):
        self.arm = arm
        self.accepted = 0
        self.base = 0       # nCount at InitServoEsJ: the real controller keeps counting across sessions

    def sendAndRecv(self, cmd, result):
        stress = self.arm.stress
        if stress:
            stress.latency()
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
            if stress:
                stress.observe(self.accepted - done, bool(sv and sv["t0"] is not None))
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
        self.recorded = self.stress = None
        # Bypass both hardware constructors. The only transport is this in-memory parser.
        self.driver = object.__new__(ElfinArm)
        self.driver.box_id = self.driver.rbt_id = 0
        self.driver.cps = object.__new__(CPSClient)
        self.transport = ServoTransport(self)
        self.driver.cps.g_clients = [self.transport]

    def read_pose_with_joints(self):
        return self.read_tcp_pose().as_tuple(), tuple(self.q) if self.q is not None else None

    def read_linear_max_vel(self):
        return self.vmax or super().read_linear_max_vel()

    def inverse_kin(self, pose, seed, tcp=None):
        if self.stress:
            self.stress.latency(ik=True)
        angles = super().inverse_kin(pose, seed, tcp)
        if angles is None or self.recorded is None:
            return angles
        return [round(float(v), 3) for v in angles]  # simulate controller quantization

    def servo_prepare(self):
        if self.recorded is not None:
            self.recorded.append([])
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
        if self.recorded is not None:
            self.recorded[-1].append(np.asarray(self.transport.points))
        self.packets += 1
        self.count += len(points)
        self.servo_log.clear()

    def servo_begin(self, dt_s, lookahead_s):
        self.driver.servo_begin(dt_s, lookahead_s)
        self.starts.append(len(self.servo["pts"]))
        super().servo_begin(dt_s, lookahead_s)


def stream_metrics(chunks, recorded, period_ms):
    """Finite differences of actual serialized joint setpoints, never across pauses."""
    dt = period_ms / 1000.
    stats = {}
    for name, arrays in (("xyz", [c["poses"][:, :3] for c in chunks]),
                         ("joints", [np.vstack(packets) for packets in recorded])):
        for order, tag in ((2, "acc"), (3, "jerk")):
            values = [np.diff(points, order, axis=0) / dt**order for points in arrays if len(points) > order]
            if values:
                change = np.vstack(values)
                stats[name + "_" + tag] = dict(peak=float(np.linalg.norm(change, axis=1).max()),
                                                rms=float(np.sqrt((change**2).sum(axis=1).mean())),
                                                axis_peak=np.max(np.abs(change), axis=0).round(2).tolist())
    return stats


class OptimizedReplay(M.Machine):
    """Only this simulated machine can run the alternative shown in the viewer."""
    def _servo_stages(self, cmds, pauses, pose, acc, pct, dt):
        stages = super()._servo_stages(cmds, pauses, pose, acc, pct, dt)
        if not stages:
            return stages
        selected, self.comparison = review.choose(cmds, pauses, pose, acc, pct, dt, stages)
        return selected


def replay(file, state, seed_j6=0, lift=0, log=print, *, auto_j6=False, period_ms=10, scan=False, preview=None,
           scene="reference", adaptive=0, seed=16, stress="ideal", profile=None, trace_dir=None,
           survey_only=False, optimize=False, verify=0, servo_fast=False):
    if servo_fast and period_ms != 10:
        raise ValueError("Ускоренный расчёт требует периода 10 мс")
    if period_ms == 40 and profile:
        raise ValueError("Подбор параметров доступен при 10 и 20 мс")
    if verify:
        scan = True
    # The panel downloads /mill/api/state. Older captures only contain its machine field.
    state = state.get("machine", state)
    if (len(state.get("points", [])) != 4 or any(p is None for p in state["points"])
            or not (state.get("live") or {}).get("flange")):
        raise ValueError("Для повтора нужны четыре касания UCS и поза фланца в снимке состояния")
    clock = Clock()
    with tempfile.TemporaryDirectory() as tmp, patch.object(paths, "MILLING_DIR", tmp), \
            patch.object(M, "time", clock), patch.object(sim, "time", clock):
        points = state["points"]
        if scene == "flat":
            # A flat reference requires the fourth taught corner on the UCS plane.
            a, b, c, d = np.asarray(points, float)
            normal = np.cross(b-a, c-a)
            normal /= np.linalg.norm(normal)
            points = [*points[:3], (d - normal * ((d-a) @ normal)).tolist()]
        rpy = state["live"]["flange"][3:]
        arm = ReplayArm((*points[0], *rpy), state.get("lin_vmax"))
        arm.use_kinematics(kin, (0, 0, 120, 0, 60, seed_j6))
        if scan:
            arm.recorded = []
        messages = []

        def message(text, level="info"):
            messages.append(text)
            log(text)

        def tick():
            # Accelerated simulation may outrun the disk by orders of magnitude.
            # Yield real time only in replay, never on a controller or its virtual clock.
            if m.trace and not m.trace.closed:
                until = time.monotonic() + 5
                while m.trace.events.qsize() > 2000 and not m.trace.error and time.monotonic() < until:
                    time.sleep(.005)
            if arm.stress and stress != "ideal":
                if not m.servo_fast_pending:
                    clock.sleep(.005 if m.calculation_pending else .05)
                clock.sleep(arm.stress.rng.uniform(0., .004))
                sv = m.job and m.job.get("servo")
                if (stress == "stall" and sv and sv["started"] is not None
                        and sv["k_push"] < len(sv["chunks"][sv["ci"]]["poses"])
                        and not arm.stress.report["stalls"]):
                    arm.stress.report["stalls"] += 1
                    clock.sleep(3.)
            else:
                clock.sleep(0.05)
            m.tick()

        machine_type = OptimizedReplay if optimize else M.Machine
        m = machine_type(arm, message, str(Path(tmp) / "settings.json"))
        m.trace_root = trace_dir
        m.recent_messages = lambda: messages[-30:]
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
            survey = None
            if scan:
                from experiments.milling.scan_cycle_sim import scan_and_touch
                survey = scan_and_touch(m, clock, tmp, log, scene=scene, adaptive=adaptive, seed=seed, verify=verify)
                if survey_only:
                    return dict(survey=survey)
            m.command("check")
            while m._check_job:
                tick()
            if not m.check or m.check["unchecked"]:
                raise RuntimeError("Неполная проверка")
            return dict(j6=m.check["j6"], digest=m.check["digest"], counts=m.check["counts"], worst=m.check["worst"],
                        seed_j6=seed_j6, lift=lift, zero=m.zero, period_ms=period_ms,
                        calls=m.check["calls"], survey=survey, servo_fast=servo_fast)

        result = teach_and_check()
        if survey_only:
            return result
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
                m.command("run", lift=lift, period_ms=period_ms, servo_fast=servo_fast)
            except RuntimeError as exc:
                if "красные" in str(exc) and not arm.count and not m.job:
                    return dict(result, blocked=True)
                raise
            raise AssertionError("Нет блокировки красной проверки")
        if profile:
            if lift:
                raise ValueError("Подбор параметров рассчитан для полного прогона без подъёма")
            trial = tuning.recommend(*m.tuning_input(period_ms))
            choice = trial["rows"][trial["best"][profile]]
            m.command("limits", acc=choice["acc"])
            m.command("speed", pct=choice["pct"])
            m.command("check")
            while m._check_job:
                tick()
            if not m.check or m.check["unchecked"] or m.check["worst"] == "bad":
                raise RuntimeError("После подбора путь не прошёл проверку")
            result.update(tuning=trial, chosen=choice, counts=m.check["counts"])
            log(f"СИМ {profile} {choice}")
        if preview is not None:
            from experiments.milling.material_preview import page
            if preview.suffix.lower() != ".html" or preview.exists():
                raise ValueError("Нужен новый файл HTML для предпросмотра")
            snapshot = Path(tmp) / "preview.json"
            captured = m.snapshot()
            captured["live"]["flange"] = list(m.pose)
            snapshot.write_text(json.dumps(captured, ensure_ascii=False), encoding="utf-8")
            html = page(file, snapshot, period_ms=period_ms, lift_mm=lift)
            preview.parent.mkdir(parents=True, exist_ok=True)
            with preview.open("x", encoding="utf-8") as output:
                output.write(html)
        m.command("run", lift=lift, period_ms=period_ms, servo_fast=servo_fast)
        if m._confirm:
            m.command("run", lift=lift, period_ms=period_ms, servo_fast=servo_fast)
        if optimize:
            result["optimization"] = m.comparison
            m._record("sim_optimization", **m.comparison)
        job = m.job
        arm.stress = Stress(clock, stress, seed)
        chunks = job["servo"]["chunks"]
        planned = sum(len(c["poses"]) for c in chunks)
        approach = [U.to_ucs(m.ucs, c["to"]) for c in job["cmds"] if c.get("approach")]
        start = U.to_ucs(m.ucs, job["start_pose"])
        # After five contacts the guide has already retracted vertically to transfer height.
        above = scan and start[2] >= 20 - .001 and approach and abs(approach[0][2] - start[2]) <= .001
        if not above and (len(approach) < 2 or math.dist(start[:2], approach[0][:2]) > .001
                          or approach[0][2] <= start[2] or abs(approach[0][2] - approach[1][2]) > .001):
            raise AssertionError(f"Ошибка отхода от последнего касания {start} -> {approach}")
        pauses = []
        deadline = clock.now + sum(c["seconds"] + 15 for c in chunks)
        while m.job and clock.now < deadline:
            tick()
            if m.job and job["paused"]:
                pauses.append(job["pause_k"])
                m.command("resume")  # operator in this simulation only
        if m.job:
            m.abort("Превышено время симуляции")
            raise AssertionError("Таймаут программы")
        if trace_dir:
            if not m.trace:
                raise RuntimeError(m.trace_error)
            m.trace.worker.join(60)
            if not m.trace.ready or m.trace.dropped:
                raise RuntimeError(m.trace.error or f"Неполная телеметрия, пропуски {m.trace.dropped}")
            result["trace"] = str(m.trace.path)
        result["transport"] = arm.stress.report
        result["min_buffer_points"] = job["servo"]["min_buffer_points"]
        if stress in ("stall", "slow_ik") and m.last_servo_error:
            if m.resume_at or arm.servo is not None:
                raise AssertionError("Поток не остановлен после сбоя")
            return dict(result, blocked=True, failure=m.last_servo_error, samples=arm.count, starts=arm.starts)
        if (m.job or arm.faults or arm.count != planned or len(arm.starts) != len(chunks)
                or pauses != sorted(job["pauses"]) or job["servo"]["ci"] != len(chunks)
                or messages[-1] != m._done_text(job)):
            raise AssertionError(messages[-3:])
        tick()
        if scan:
            result["vibration"] = tuning.evaluate(chunks, period_ms / 1000) if period_ms != 40 else None
            result["metrics"] = stream_metrics(chunks, arm.recorded, period_ms)
            result["metrics"]["transitions"] = transition_peaks(chunks, job["cmds"], job["start_pose"], period_ms)
            result["plan_s"] = round(sum(c["seconds"] for c in chunks), 3)
        return dict(result, blocked=False, commands=len(job["cmds"]), samples=arm.count, packets=arm.packets,
                    starts=arm.starts, pauses=pauses, simulated_s=round(clock.now-job["t0"], 2),
                    approach=approach, final=m.snapshot()["live"]["prog"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("program", type=Path)
    parser.add_argument("--state", required=True, type=Path, help="JSON machine snapshot with four contacts")
    parser.add_argument("--seed-j6", type=float, default=0.0, help="simulated IK seed only")
    parser.add_argument("--auto-j6", action="store_true", help="repeat setup on the selected simulated winding")
    parser.add_argument("--period-ms", type=int, choices=M.SV.PERIODS_MS, default=10)
    parser.add_argument("--servo-fast", action="store_true", help="Расчёт без паузы между порциями IK при 10 мс")
    parser.add_argument("--preview", type=Path, help="new offline 3D HTML with the applied survey")
    parser.add_argument("--scan", action="store_true", help="synthetic stationary Ferret views and 5 contacts")
    from experiments.milling.scan_cycle_sim import SCENES
    parser.add_argument("--scene", choices=SCENES, default="reference")
    parser.add_argument("--adaptive", type=int, choices=(5,7), default=0)
    parser.add_argument("--verify", type=int, choices=(1, 2, 3), default=0,
                        help="Independent simulated height contacts before applying the map")
    parser.add_argument("--seed", type=int, default=16)
    parser.add_argument("--stress", choices=("ideal","jitter","stall","slow_ik"), default="ideal")
    parser.add_argument("--optimize", action="store_true", help="Подбор времени в симуляторе")
    parser.add_argument("--profile", choices=tuple(tuning.BUDGETS))
    parser.add_argument("--trace-dir", type=Path)
    parser.add_argument("--survey-only", action="store_true")
    parser.add_argument("--lift", type=float, default=0.0)
    args = parser.parse_args()
    snapshot = json.loads(args.state.read_text(encoding="utf-8-sig"))
    print(json.dumps(replay(args.program, snapshot, args.seed_j6, args.lift, auto_j6=args.auto_j6,
                            period_ms=args.period_ms, scan=bool(args.scan or args.adaptive or args.survey_only or args.scene != "reference"),
                            preview=args.preview, scene=args.scene, adaptive=args.adaptive, seed=args.seed, verify=args.verify,
                            stress=args.stress, profile=args.profile, trace_dir=args.trace_dir,
                            survey_only=args.survey_only, optimize=args.optimize, servo_fast=args.servo_fast), ensure_ascii=False))
