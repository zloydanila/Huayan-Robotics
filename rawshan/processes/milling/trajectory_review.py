"""Read-only comparison of ServoEsJ timing variants. No controller or machine state."""
import base64

import numpy as np

from rawshan.processes.milling import servo, tuning

TIME_BUDGET = .03


def targets(cmds, start):
    """Same command boundaries as the A4 regression. A feed drop after a rapid is a plunge proxy."""
    p, _, feed, k = servo.polyline(cmds, start)
    if len(p) < 3:
        return {}
    d = np.diff(p, axis=0)
    u = d / np.linalg.norm(d, axis=1)[:, None]
    boundary = k[2:] != k[1:-1]
    fast = np.array([bool(c.get("fast")) for c in cmds])
    events = dict(turns=(u[:-1] * u[1:]).sum(axis=1) < .7,
                  plunges=fast[k[1:-1]] & (feed[1:] < feed[:-1]))
    return {name: k[2:][mask & boundary] for name, mask in events.items()}


def windows(chunks, events, dt):
    """Peak jerk within ±50 ms of each junction. Never span a pause."""
    half = max(1, round(.05 / dt))
    offset = 0
    for ch in chunks:
        ids = ch["cmd"]
        if len(ids) >= 2 * half + 4:
            jerk = np.linalg.norm(np.diff(ch["poses"][:, :3], 3, axis=0), axis=1) / dt**3
            for name, commands in events.items():
                ids_in = commands[(commands > ids[0]) & (commands <= ids[-1])]
                at = np.searchsorted(ids, ids_in)
                ok = (at > half + 3) & (at < len(jerk) - half - 3)
                if ok.any():
                    window = at[ok, None] + np.arange(-half - 1, half)
                    peak = window[np.arange(len(window)), jerk[window].argmax(axis=1)]
                    yield name, jerk[peak], peak + 2 + offset, ids_in[ok]
        offset += round(ch["seconds"] / dt)


def transition_peaks(chunks, cmds, start_pose, period_ms):
    peaks = {}
    for key, values, _, _ in windows(chunks, targets(cmds, start_pose), period_ms / 1000):
        peaks.setdefault(key, []).extend(values)
    return {name: dict(n=len(x), median=round(float(np.median(x)), 1),
                       p95=round(float(np.percentile(x, 95)), 1), max=round(float(max(x)), 1))
            for name, x in peaks.items()}


def score(chunks, dt, events, acc, adaptive):
    metrics = tuning.evaluate(chunks, dt)
    metrics.update(acc=acc, adaptive=adaptive, turns=0., plunges=0.)
    for key, values, _, _ in windows(chunks, events, dt):
        metrics[key] = max(metrics[key], round(float(values.max()), 2))
    return metrics


def rank(row, base):
    """Without a strict improvement, select the unmodified timeline."""
    if row["seconds"] > base["seconds"] * (1 + TIME_BUDGET):
        return None

    def metrics(x):
        return [x["jerk"], x["turns"], x["plunges"], *x["peak_mm"], *x["rms_mm"]]

    ratios = [(a + 1e-8)/(b + 1e-8) for a, b in zip(metrics(row), metrics(base))]
    if max(ratios) > 1:
        return None
    time_ratio = row["seconds"] / base["seconds"]
    return round(float(.50*np.mean(ratios[:3]) + .30*np.mean(ratios[3:]) + .20*time_ratio), 7)


def choose(cmds, pauses, start, acc, pct, dt, original):
    """Returns the exact chosen stages for replay. Never changes the supplied commands."""
    events = targets(cmds, start)
    base = score(original, dt, events, acc, False)
    base["score"] = 1.
    rows, best, chosen = [base], 0, original
    options = dict.fromkeys([acc] + [round(acc*r/50)*50 for r in (.9, .8, .7)])
    for a in options:
        if not 50 <= a <= acc or not events:
            continue
        try:
            candidate = servo.chunks(cmds, pauses, start, a, pct, playback_dt=dt, preview_bends=True)
        except RuntimeError:
            continue
        if sum(len(ch["poses"]) for ch in candidate) > 1_000_000:
            continue
        row = score(candidate, dt, events, a, True)
        row["score"] = rank(row, base)
        rows.append(row)
        if row["score"] is not None and row["score"] < rows[best]["score"]:
            best, chosen = len(rows)-1, candidate
    return chosen, dict(rows=rows, best=best, budget=TIME_BUDGET)


def describe(chunks, cmds, start, dt, base):
    """Quantize only the colour overlay. Events and comparisons use unrounded poses."""
    size = 1 + round(sum(c["seconds"] for c in chunks) / dt)
    heat = np.zeros(size)
    points = {}

    def collect(key, values, ticks, ids):
        if not len(values):
            return
        top = np.argsort(-values, kind="stable")[:32]
        points.setdefault(key, []).extend(dict(tick=int(ticks[i]), line=int(cmds[ids[i]]["line"]),
                                                value=round(float(values[i]), 6)) for i in top)

    for key, values, ticks, ids in windows(chunks, targets(cmds, start), dt):
        collect(key, values, ticks, ids)
    offset = 0
    for ch in chunks:
        xyz = ch["poses"][:, :3]
        n = round(ch["seconds"]/dt)
        if len(xyz) == n:  # G4
            offset += n
            continue
        a = np.diff(np.pad(xyz, ((1,1),(0,0)), mode="edge"), 2, axis=0) / dt**2
        jerk = np.r_[0., np.linalg.norm(np.diff(a, axis=0), axis=1) / dt]
        response = np.zeros(len(a))
        for hz, peak in zip(tuning.MODES_HZ, base["peak_mm"]):
            # Kernel starts at t+dt. Ring-down after the stop is not a new tool position.
            energy = tuning.response_energy(a, dt, hz)
            np.maximum(response[1:], np.sqrt(energy[:len(a)-1])/max(1e-8, peak), out=response[1:])
        risk = np.maximum(jerk/max(1e-6, base["jerk"]), response)
        section = heat[offset:offset+n+1]
        np.maximum(section, risk, out=section)
        for key, values in (("jerk", jerk), ("response", 100*response)):
            # One local maximum per 0.3 s block, then non-maximum suppression below.
            step = max(1, round(.3/dt))
            blocks = np.pad(values, (0, -len(values) % step)).reshape(-1, step)
            ix = blocks.argmax(axis=1) + step*np.arange(len(blocks))
            collect(key, values[ix], ix + offset, ch["cmd"][ix])
        offset += n
    for key, group in points.items():
        chosen = []
        for e in sorted(group, key=lambda x: -x["value"]):
            if e["value"] > 0 and all(abs(e["tick"]-q["tick"])*dt > .25 for q in chosen):
                chosen.append(e)
            if len(chosen) == 12:
                break
        points[key] = chosen
    return dict(events=points, heat=base64.b64encode(np.rint(255*heat.clip(0, 1)).astype('u1')).decode())
