"""Offline-only experiment for the interrupted A4 job. No hardware backend or command export."""
import argparse
import hashlib
import json
import math
import random
import tempfile
import zipfile
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from experiments.milling.servo_cycle_sim import Clock, ReplayArm, stream_metrics
from rawshan.core import paths
from rawshan.hw.arm import elfin_arm, elfin_kinematics as kin
from rawshan.processes.milling import gcode, machine as M, servo as SV
from rawshan.station.sim import arm as sim

# Hypothetical flange transform to keep the simulated controller different from the nominal IK.
# This is NOT a calibration of the user's robot.
OFFSET = (-1.6, .5, 5.7, 0., .03, -.15)


def load_job(path, *, windows=False):
    """Deliberately narrow replay fixture. No extraction, settings writes or G-code execution."""
    with zipfile.ZipFile(path) as archive:
        def read(name):
            if archive.getinfo(name).file_size > 16 * 1024**2:
                raise ValueError(f"Слишком большой файл {name}")
            return archive.read(name)

        state = json.loads(read("mill_state.json"))
        summary = json.loads(read("summary.json"))
        program = read("program.nc")
        cmds = json.loads(read("commands.json"))
        events = [json.loads(line) for line in read("events.jsonl").splitlines()]
    digest = hashlib.sha256(program).hexdigest()
    if digest != state["check"]["digest"]:
        raise ValueError("Хеш программы отличается от проверенного")
    lift = 10 if windows else 0
    if (summary["from_line"] or summary["lift"] != lift or summary["period_s"] != .01
            or summary["dropped"] or state["speed_pct"] != 100):
        raise ValueError(f"Нужен журнал от начала при 100%, 10 мс и подъёме {lift} мм")
    marks = gcode.parse(program.decode("utf-8-sig")).events
    spindle = 3 if windows else 2  # lifted fixture includes a separate retract
    if (len(cmds) <= spindle or [(e.kind, bool(e.start)) for e in marks] !=
            [("spindle", True), ("spindle", False), ("end", False)]
            or not cmds[spindle - 1]["line"] < marks[0].line < cmds[spindle]["line"]
            or marks[1].line <= cmds[-1]["line"]):
        raise ValueError("Ожидался один запрос включения после подвода и выключение в конце")
    seed = next((e["joints"] for e in events if e["event"] == "pose"), None)
    if np.shape(seed) != (6,) or not np.isfinite(seed).all():
        raise ValueError("В журнале нет исходных углов")
    if windows:
        # stream.build suppresses spindle prompts during an air run. Replay the plan,
        # not historical push packets sampled with different approach acceleration.
        return dict(cmds=cmds, start=summary["start_pose"], state=state, pauses={},
                    seed=seed, logged=[], digest=digest)
    logged = [[], []]
    for e in events:
        if e["event"] == "push":
            ci = e["chunk"]
            if ci not in (0, 1) or len(logged[ci]) != e["first"]:
                raise ValueError("Нужен непрерывный журнал двух подводов без основного участка")
            logged[ci].extend(e["joints"])
    return dict(cmds=cmds, start=summary["start_pose"], state=state, pauses={2: "M3"},
                seed=seed, logged=[np.asarray(rows, float) for rows in logged], digest=digest)


def plan(job, dt=.01):
    st = job["state"]
    # The 17 Dec fixture predates the independent 500 mm/s² approach cap.
    # Only the historical holdout must match those already logged data.
    acc = st["limits"]["acc"]
    cap = acc if job["logged"] else SV.APPROACH_ACC
    with patch.object(SV, "APPROACH_ACC", cap):
        chunks = SV.chunks(job["cmds"], job["pauses"], job["start"], acc, st["speed_pct"], playback_dt=dt)
    if len(chunks) != 3 or any(q.shape != c["poses"].shape or not np.isfinite(q).all()
                               for q, c in zip(job["logged"], chunks)):
        raise ValueError("Подводы не совпали с архивом")
    return chunks


def solutions(chunks, seed):
    """Build the full simulated reference independently of any anchor spacing."""
    tables = []
    local_seed = seed
    for ch in chunks:
        nominal = np.empty_like(ch["poses"], dtype=float)
        full = np.empty_like(nominal)
        for k, p in enumerate(ch["poses"]):
            q = kin.ik(p, seed, OFFSET)
            local_seed = kin.ik(p, local_seed)
            if local_seed is None or q is None:
                raise ValueError(f"Нет решения IK в позиции {k}")
            seed = [round(v, 3) for v in q]
            full[k], nominal[k] = seed, local_seed
        tables.append((nominal, full))
    return tables


def interpolate(nominal, measured, stride):
    """Use only the two surrounding samples of the *difference*, never resample the path."""
    if stride < 1 or len(nominal) == 0 or nominal.shape != measured.shape:
        raise ValueError("Неверный шаг или несовпадающие массивы")
    if stride == 1:
        return measured
    anchors = np.unique(np.r_[0:len(nominal):stride, len(nominal)-1])
    residual = measured[anchors] - nominal[anchors]
    if (not np.isfinite(residual).all() or np.abs(residual).max() > SV.FILTER_MAX_DEG
            or (len(anchors) > 1 and
                np.any(np.abs(np.diff(residual, axis=0)) > SV.FILTER_STEP_DEG * np.diff(anchors)[:, None]))):
        raise ValueError("Опорная поправка вне диапазона")
    k = np.arange(len(nominal))
    out = nominal + np.column_stack([np.interp(k, anchors, d) for d in residual.T])
    out[anchors] = measured[anchors]
    return out


class SyntheticArmModel:
    JOINT_MIN, JOINT_MAX = kin.JOINT_MIN, kin.JOINT_MAX

    @staticmethod
    def ik(pose, seed):
        return kin.ik(pose, seed, OFFSET)

    @staticmethod
    def fk(q):
        return kin.fk(q, OFFSET)


def needs_query(index, stride):
    # Charge for the next anchor BEFORE the first sample depending on it, including a short tail.
    return index == 0 or (index - 1) % stride == 0


def replay(job, chunks, tables, *, ik_ms, stride=1, jitter=False, period_ms=10, seed=20261217, idle_ms=5):
    """Run the actual solver, filter, safety checks, package encoder and in-memory receiver.

    A table models historical runs. With tables=None, let the current Machine choose
    its own anchors and solve each controller request in the synthetic arm instead.
    """
    windows = tables is None
    dt = period_ms / 1000
    inputs = [] if windows else [interpolate(local, full, stride) for local, full in tables]
    if not windows and stride > 1:
        # Ensure skipping calls did not rely on a seed from an unmeasured reference point.
        previous = job["seed"]
        for ch, rows in zip(chunks, inputs, strict=True):
            for k in np.unique(np.r_[0:len(rows):stride, len(rows)-1]):
                q = kin.ik(ch["poses"][k], previous, OFFSET)
                if q is None or not np.array_equal([round(v, 3) for v in q], rows[k]):
                    raise ValueError("Разные решения IK при расчёте только по опорным точкам")
                previous = rows[k]
    clock, rng = Clock(), random.Random(seed)
    began = clock.now
    def model(*args, **kwargs):
        clock.sleep(.0006)
        return kin.ik(*args, **kwargs)

    # The historical oracle models the requested stride. Never sample its table twice.
    with (patch.object(SV, "IK_EVERY", stride if windows else 1),
          patch.object(M, "KIN", SimpleNamespace(ik=model) if windows else kin),
          tempfile.TemporaryDirectory() as tmp, patch.object(paths, "MILLING_DIR", tmp),
          patch.object(sim, "time", clock), patch.object(M, "time", clock),
          patch.object(elfin_arm, "time", clock)):
        st = job["state"]
        arm = ReplayArm(job["start"], st["lin_vmax"])
        arm.use_kinematics(SyntheticArmModel, job["seed"])
        arm.recorded = []
        m = M.Machine(arm, lambda *a: None, str(Path(tmp) / "settings.json"))
        m.on_connect()
        m.fixed_rpy, m.ucs = st["fixed_rpy"], st["ucs"]
        m._store["tool_axis"] = st["tool_axis"]
        sv = dict(chunks=chunks, dt=dt, ci=0, joints=[], k_ik=0, k_push=0, started=None,
                  t_read=0., seed=list(arm.q), jump=SV.jump_limits(m.vmax), pct=100.,
                  servo_fast=windows and idle_ms == 0)
        m.job = dict(cmds=job["cmds"], pauses=job["pauses"], servo=sv, cur=0, asked=set(),
                     paused=False, held=False, prompt="")
        calls = 0
        buffers, leads, rates = [], [], []
        transport = arm.transport.sendAndRecv

        def oracle(pose, previous, tcp):
            nonlocal calls
            if windows:
                calls += 1
                clock.sleep(.001 * ik_ms)
                q = SyntheticArmModel.ik(pose, previous)
                return None if q is None else [round(v, 3) for v in q]
            ci, k = sv["ci"], sv["k_raw"]
            if tuple(chunks[ci]["poses"][k]) != pose:
                raise ValueError("Запрошена другая поза")
            if stride > 1:
                clock.sleep(.0002)  # additional local compute budget per sample
            if needs_query(k, stride):
                calls += 1
                clock.sleep(.001 * ik_ms * (rng.uniform(.8, 1.2) if jitter else 1))
            return inputs[ci][k]

        def send(command, result):
            push = command.startswith("Push")
            delay = 63 if push else 13
            if jitter:
                delay = rng.choice((62, 62, 62, 63, 63, 63, 78)) if push else rng.uniform(8, 18)
                if rng.random() < .01:
                    delay += rng.uniform(40, 100)
            clock.sleep(delay / 1000)
            live = sv["started"] is not None and (windows or sv["ci"] == len(chunks) - 1)
            if live and push:
                leads.append(dt * sv["k_push"] - (clock.now - sv["started"]))
                if leads[-1] <= 0:
                    raise RuntimeError("В модели новый пакет пришёл после исчерпания предыдущего")
            code = transport(command, result)
            if live and command.startswith("Read"):
                buffers.append(int(result[2]) - int(result[1]))
            return code

        arm.inverse_kin, arm.transport.sendAndRecv = oracle, send
        reason = "Лимит времени"
        try:
            while clock.now - began < 2 * sum(c["seconds"] for c in chunks) + 60:
                pose_ms = rng.uniform(8, 16) + rng.uniform(0, 4) if jitter else 12
                wait = idle_ms if m.calculation_pending else 50
                if windows:  # mirror the service sleep after each tick, including the first
                    wait = 0 if clock.now == began or m.servo_fast_pending else 5 if m.calculation_pending else 50
                clock.sleep((wait + pose_ms) / 1000)
                m.pose, _ = arm.read_pose_with_joints()
                done = m._servo_tick(m.job)
                if sv.get("filter_note"):
                    raise RuntimeError(sv["filter_note"])
                if done:
                    reason = "ok"
                    break
                if len(arm.starts) > len(rates):
                    rates.append(sv["ik_per_s"])
                if m.job["paused"]:
                    m.job["asked"].add(m.job["pause_k"])
                    m.job["paused"] = False
        except RuntimeError as err:
            reason = str(err)
        stats = dict(period_ms=period_ms, stride=stride, ik_ms=ik_ms, jitter=jitter, seed=seed, idle_ms=idle_ms,
                     result=reason, elapsed_s=round(clock.now-began, 4), points=arm.count,
                     packets=arm.packets, queries=calls, start_rates=rates,
                     observed_min=min(buffers, default=None),
                     lead_ms=round(min(leads)*1000, 3) if leads else None)
        if windows:
            stats.update(simulation="windows", program_sha256=job["digest"], commands=len(job["cmds"]),
                         chunks=[len(c["poses"]) for c in chunks], lift_mm=10, servo_fast=sv["servo_fast"],
                         model_ms=.6, push_ms=63, rpc_ms=13, service_ms=12)
        if reason != "ok":
            return stats, []
        wire = [np.vstack(packets) for packets in arm.recorded]
        if [q.shape for q in wire] != [ch["poses"].shape for ch in chunks]:
            raise ValueError("Некоторые команды не дошли до приёмника")
        stats["wire_sha256"] = hashlib.sha256(np.vstack(wire).astype("<f8").tobytes()).hexdigest()
        stats["jerk"] = stream_metrics(chunks, arm.recorded, period_ms)["joints_jerk"]
        return stats, wire


def xyz(rows, tcp=OFFSET):
    """Vectorized FK of the simulated flange. Tested against kin.fk_T; keep memory bounded."""
    out = np.empty((len(rows), 3))
    tool = kin._END @ kin.pose_to_T(tcp) if tcp is not None else kin._END
    for start in range(0, len(rows), 16384):
        q = np.radians(rows[start:start+16384])
        t = kin._BASE
        rot = np.tile(np.eye(4), (len(q), 1, 1))
        for origin, col in zip(kin._ORIGINS, q.T, strict=True):
            rot[:, 0, 0] = rot[:, 1, 1] = np.cos(col)
            rot[:, 1, 0] = np.sin(col)
            rot[:, 0, 1] = -rot[:, 1, 0]
            t = t @ origin @ rot
        out[start:start+len(q)] = (t @ tool)[:, :3, 3]
    return out


def errors(delta, z_axis):
    dist = np.linalg.norm(delta, axis=1)
    return dict(max_mm=round(float(dist.max()), 6),
                p99_mm=round(float(np.percentile(dist, 99)), 6),
                max_z_mm=round(float(np.abs(delta @ z_axis).max()), 6))


def approach_errors(job, tables, stride):
    """Hold out already transmitted approach commands, without re-filtering archived values."""
    delta = []
    for (local, _), measured in zip(tables[:2], job["logged"], strict=True):
        reconstructed = interpolate(local, measured, stride)
        reconstructed = np.array([[round(float(v), 4) for v in q] for q in reconstructed])
        delta.append(xyz(reconstructed, None) - xyz(measured, None))
    z_axis = kin.rpy_to_R(*job["state"]["ucs"][3:])[:, 2]
    return errors(np.vstack(delta), z_axis)


def report(job, seed=20261217):
    reference = plan(job)
    tables = solutions(reference, job["seed"])
    print(json.dumps(dict(program_sha256=job["digest"], commands=len(job["cmds"]),
                          chunks=[len(c["poses"]) for c in reference],
                          holdout={k: approach_errors(job, tables, k) for k in (4, 6, 8)})), flush=True)
    target = np.vstack([c["poses"][:, :3] for c in reference])
    normal = kin.rpy_to_R(*job["state"]["ucs"][3:])[:, 2]
    baseline = None
    for period, cost, step, noise, idle in (
            (10, 4, 1, True, 5), (10, 14.9, 1, False, 5), (20, 14.9, 1, False, 5),
            (40, 14.9, 1, False, 5), (10, 5.1, 1, False, 5), (10, 5.1, 1, False, 0),
            (10, 5.1, 1, True, 0), (10, 14.9, 1, False, 0), (10, 0, 1, False, 5),
            (10, 14.9, 4, True, 5), (10, 14.9, 6, True, 5), (10, 14.9, 8, True, 5)):
        chunks = reference if period == 10 else plan(job, period / 1000)
        if any(not np.array_equal(a["poses"], b["poses"])
               for a, b in zip(chunks, reference, strict=True)):
            raise ValueError("Разные траектории для разных периодов")
        stats, wire = replay(job, chunks, tables, period_ms=period, ik_ms=cost, stride=step,
                             jitter=noise, idle_ms=idle, seed=seed)
        if cost == 0:
            # Playback of precomputed angles. Account separately for the earlier full IK pass.
            batch = math.ceil(SV.IK_BUDGET_S / .0149)
            prep = sum(.0149*len(c["poses"]) + .017*math.ceil(len(c["poses"])/batch) for c in chunks)
            stats.update(precompute_s=round(prep, 4), total_s=round(stats["elapsed_s"] + prep, 4))
        if wire:
            actual = xyz(np.vstack(wire))
            if baseline is None:
                baseline = actual
            stats["vs_full_ik"] = errors(actual-baseline, normal)
            stats["vs_plan"] = errors(actual-target, normal)
        elif baseline is None:
            raise RuntimeError(f"Эталон не завершён. {stats['result']}")
        print(json.dumps(stats, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path, help="Диагностика остановки герба после двух подводов")
    parser.add_argument("--seed", type=int, default=20261217, help="Сценарий колебаний задержек")
    parser.add_argument("--windows", type=int, choices=(1, 10), help="Модель задержек Windows, шаг IK в точках. "
                        "Нужен ZIP прогона с подъёмом 10 мм")
    parser.add_argument("--fast", action="store_true", help="Без паузы между тактами расчёта в модели Windows")
    args = parser.parse_args()
    if args.windows:
        job = load_job(args.archive, windows=True)
        stats, _ = replay(job, plan(job), None, ik_ms=20.8, stride=args.windows, idle_ms=0 if args.fast else 5)
        print(json.dumps(stats, ensure_ascii=False))
    elif args.fast:
        parser.error("--fast требует --windows")
    else:
        report(load_job(args.archive), seed=args.seed)
