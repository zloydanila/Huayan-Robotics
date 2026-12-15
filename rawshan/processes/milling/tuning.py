"""Offline screening of timing choices on the same path. No controller or file access."""
import math

import numpy as np

from rawshan.processes.milling import servo


# Hypotheses, NOT measured E10-L modes. Each axis is driven by base acceleration.
MODES_HZ = (8., 14., 22.)
DAMPING = .12
BUDGETS = {"fast": 0., "balanced": .05, "precision": .15}


def response_energy(acceleration, dt, hz, damping=DAMPING):
    """Sampled relative deflection in mm, x'' + 2ζω x' + ω² x = -a, held a per tick."""
    if not (0 < damping < 1 and 0 < hz < .5 / dt):
        raise ValueError("Недопустимая частота или затухание")
    w = 2 * math.pi * hz
    wd = w * math.sqrt(1 - damping**2)
    # Differences of the step response give the exact ZOH kernel. Include ring-down.
    t = np.arange(math.ceil(9 / (damping*w*dt)) + 1) * dt
    step = (np.exp(-damping*w*t) * (np.cos(wd*t) + damping*w/wd*np.sin(wd*t)) - 1) / w**2
    kernel = np.diff(step)
    return sum(np.convolve(axis, kernel)**2 for axis in acceleration.T)


def response(acceleration, dt, hz, damping=DAMPING):
    energy = response_energy(acceleration, dt, hz, damping)
    return float(energy.max()**.5), float(energy.sum())


def evaluate(chunks, dt):
    duration = sum(c["seconds"] for c in chunks)
    peaks = np.zeros(len(MODES_HZ))
    energy = np.zeros_like(peaks)
    jerk, samples = 0., 0
    for ch in chunks:
        xyz = ch["poses"][:, :3]
        # Include acceleration from rest and deceleration to rest. Never difference across M3.
        a = np.diff(np.pad(xyz, ((1,1),(0,0)), mode="edge"), 2, axis=0) / dt**2
        samples += len(a)
        if len(a) > 1:
            jerk = max(jerk, float(np.linalg.norm(np.diff(a, axis=0), axis=1).max() / dt))
        for i, hz in enumerate(MODES_HZ):
            peak, power = response(a, dt, hz)
            peaks[i] = max(peaks[i], peak)
            energy[i] += power
    return dict(seconds=round(duration, 3), jerk=round(jerk, 2),
                peak_mm=peaks.round(6).tolist(), rms_mm=np.sqrt(energy/max(samples, 1)).round(6).tolist())


def sweep(cmds, pauses, pose, acc, pct, period_ms=10, *, cancel=lambda: False):
    """Compare only reductions from the operator's settings, same sampling as Machine.run."""
    if period_ms not in (10, 20) or not 1 <= pct <= 100 or not 50 <= acc <= 2500:
        raise ValueError("Проверьте параметры потока")
    rows = []
    dt = period_ms / 1000.
    options = [(acc, pct)] + [(max(50., round(acc*k/50)*50.), pct) for k in (.9, .8, .65, .5, .35, .2)]
    options += [(acc, max(1, int(pct*.97))), (max(50., round(acc*.75/50)*50.), max(1, int(pct*.97)))]
    for a, v in dict.fromkeys(options):
        if cancel():
            return None
        if a > acc:
            continue
        try:
            chunks = servo.chunks(cmds, pauses, pose, a, v, playback_dt=dt)
            if not chunks:
                raise RuntimeError("Нет движений")
            metrics = evaluate(chunks, dt)
            del chunks
        except RuntimeError:
            if not rows:
                raise
            continue
        rows.append(dict(acc=a, pct=v, **metrics))
    base = rows[0]
    for r in rows:
        # Worst modal peak and mean RMS relative to the original, plus discrete jerk.
        peak = max((x+1e-6)/(y+1e-6) for x,y in zip(r["peak_mm"], base["peak_mm"]))
        rms = (sum(r["rms_mm"])+1e-6)/(sum(base["rms_mm"])+1e-6)
        r["score"] = round(.45*peak + .35*rms + .2*(r["jerk"]+1)/(base["jerk"]+1), 6)
    best = {}
    for key, budget in BUDGETS.items():
        feasible = [i for i, r in enumerate(rows) if r["seconds"] <= base["seconds"]*(1+budget)
                    and r["jerk"] <= base["jerk"] and all(
                        a <= b+1e-6 for a,b in zip(r["peak_mm"], base["peak_mm"]))]
        best[key] = min(feasible, key=lambda i: (rows[i]["score"], rows[i]["seconds"]))
    return dict(period_ms=period_ms, modes_hz=list(MODES_HZ), damping=DAMPING, rows=rows, best=best)


def recommend(program, digest, build_options, pose, acc, pct, period_ms, *, cancel=lambda: False):
    from rawshan.processes.milling import programs, stream
    prog, actual = programs.parse_saved(program)
    if not prog.ok or actual != digest:
        raise RuntimeError("Программа изменилась, повторите проверку")
    cmds, pauses = stream.build(prog, **build_options)
    return sweep(cmds, pauses, pose, acc, pct, period_ms, cancel=cancel)
