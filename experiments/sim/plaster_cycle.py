"""Read-only wall experiment. The planner sees measurements, the evaluator sees ground truth."""
import math

import cv2
import numpy as np

from experiments.sim import plaster_physics as phys
from experiments.sim.plaster_preview import CELL, HEIGHT, WIDTH, encode, sample_wall, simulate
from rawshan.processes.plaster import trajectory as tr
from rawshan.processes.plaster.fill_plan import compute_fill_plan

SPEEDS = (60, 100, 140)
NOISE = (0, 0.4, 1.0)
MAX_FLOW = 48000.  # mm³/s, hypothetical pump for this experiment
RESPONSE = .055    # s, first order flow response
EXTENT = (0, WIDTH, 0, HEIGHT)
# Overlapping rectified depth images in wall grid coordinates (u right, v up).
TILES = [(x, y, x+160, y+135) for i, y in enumerate((0, 95, 190, 285))
         for x in ((0, 113, 227, 340) if i % 2 == 0 else (340, 227, 113, 0))]


def scan(surface, noise, seed):
    """Fixed registration, independent pixel noise, missing returns and per-view bias."""
    rng = np.random.default_rng(seed)
    sums = np.zeros_like(surface, dtype=float)
    counts = np.zeros_like(sums)
    for x, y, X, Y in TILES:
        crop = np.s_[y:Y, x:X]
        depth = surface[crop].astype(float)
        valid = np.isfinite(depth)
        if noise:
            depth += rng.normal(0, noise*.23) + rng.normal(0, noise, depth.shape)
            valid &= rng.random(depth.shape) > .035
        sums[crop] += np.where(valid, depth, 0)
        counts[crop] += valid
    # Normalised convolution never mixes the opening with measured heights.
    if noise:
        sums = cv2.GaussianBlur(sums, (7, 7), 1.35)
        counts = cv2.GaussianBlur(counts, (7, 7), 1.35)
    measured = np.full_like(sums, np.nan)
    np.divide(sums, counts, out=measured, where=(counts > 0) & np.isfinite(surface))
    return measured


def volume(a):
    return round(float(np.nansum(a))*CELL**2/1e6, 4)


def metrics(delta, laid):
    valid = np.isfinite(delta)
    err = np.abs(delta[valid])
    return dict(within=round(float((err <= .5).mean())*100, 2),
                missing=volume(delta.clip(min=0)), excess=volume((-delta).clip(min=0)),
                deposited=volume(laid), p95=round(float(np.percentile(err, 95)), 3))


def route_for(target, width, limit, repair=False):
    return tr.plan_trajectory(target, EXTENT, CELL, width, limit,
                              overlap=.65 if repair else tr.DEFAULT_OVERLAP)


def run(target, route, speed, constant, repair=False):
    """Replay pump response at the selected feed. Cap flow, never give the planner true heights."""
    pitch = route["pitch_mm"]
    du = route["sample_mm"]
    flow = min(MAX_FLOW, pitch*speed*(1 if repair else route["pass_mm"]))

    def samples(stroke):
        previous = 0.
        for _, request, _ in stroke["pts"]:
            if constant:
                velocity = min(180., flow/(pitch*request))
                command = flow
            else:
                velocity = speed
                command = min(MAX_FLOW, velocity*pitch*request)
            dt = du/velocity
            decay = math.exp(-dt/RESPONSE)
            # The fine pass pre-fills the nozzle before opening the outlet.
            if repair and previous == 0:
                previous = command
            mean = command + (previous-command)*(1-decay)*RESPONSE/dt
            previous = command + (previous-command)*decay
            yield velocity, min(route["pass_mm"], mean/(velocity*pitch))
    return simulate(target, route, samples=samples)


def choose(target, width, limit, speed, constant, auto, predict=None):
    """Fastest predicted path within 0.35 percentage points of best coverage."""
    scores = []
    best = {}
    for w in tr.WIDTHS_MM if auto else (width,):
        route = route_for(target, w, limit)
        for v in SPEEDS if auto else (speed,):
            events, laid = run(target, route, v, constant)
            if predict:
                laid = predict(events, route["pitch_mm"])
            stat = metrics(target-laid, laid)
            scores.append(dict(width=int(w), speed=v, seconds=round(events[-1][0], 2),
                               wait=route["wait_s"], **stat))
            best[(w, v)] = (events, laid, route)
    cutoff = max(r["within"] for r in scores)-.35
    selected = min((r for r in scores if r["within"] >= cutoff),
                   key=lambda r: (r["seconds"]+r["wait"], r["p95"], r["excess"]))
    return selected, scores, best[selected["width"], selected["speed"]]


def worsens(delta, dose):
    """Reject if squared error would not decrease or the area in tolerance would shrink."""
    finite = delta[np.isfinite(delta)]
    return (not finite.size or np.mean(finite) <= dose/2 or
            np.count_nonzero(abs(finite-dose) > .5) > np.count_nonzero(abs(finite) > .5))


def correction(measured_delta, predicted_delta, noise, limit, constant):
    """Add only where a fine band is short, with margin for the second capture's uncertainty."""
    # Require confirmation by the rescan and the first scan minus expected pump output.
    # A range camera smooths sharp strip edges, particularly at starts and reversals.
    estimate = .55*measured_delta + .45*predicted_delta
    request = np.minimum(estimate-noise*.35, measured_delta).clip(min=0)
    route = route_for(request, 40, limit, repair=True)
    events, extra = run(request, route, 60, constant, repair=True)
    # Reject a band if adding material would increase its measured squared error.
    # Preserve the motion as a dry transfer for rejected bands.
    remaining = measured_delta.copy()
    predicted = predicted_delta.copy()
    for event in events:
        _, x, y, X, Y, mm, _ = event
        if not mm:
            continue
        band = np.s_[y:Y, min(x,X):max(x,X)]
        if worsens(remaining[band], mm) or worsens(predicted[band], mm):
            event[2] = event[4] = (y+Y)/2
            event[5] = 0
            extra[band] -= mm
        else:
            remaining[band] -= mm
            predicted[band] -= mm
    if not any(row[5] for row in events):
        events = []
    return events, extra, route


def cycle(layer=5, width=60, limit=10, opening=False, constant=False, speed=100,
          noise=.4, auto=False, mix="ideal", rest=45, rule=True):
    from experiments.sim.plaster_motion import playback
    if (layer not in (2, 5, 10) or width not in tr.WIDTHS_MM or limit not in tr.PASSES_MM
            or speed not in SPEEDS or noise not in NOISE or rest not in phys.REST
            or mix not in (*phys.MIXES, "ideal")):
        raise ValueError("Недопустимые параметры стены")
    wall = sample_wall()[0].astype(float)
    if opening:
        wall[115:265, 300:400] = np.nan
    first = scan(wall, noise, 42)
    plan = compute_fill_plan(first, CELL, layer)
    target = plan["thickness_mm"]
    plane = plan["target_offset_mm"]
    physics = mix != "ideal"
    valid = np.isfinite(target)
    def predict(rows, pitch):
        return phys.treat(np.where(valid, first, np.nan), rows, plane, pitch, mix, rest, rule)[0]
    picked, scores, (events, expected, route) = choose(
        target, width, limit, speed, constant, auto, predict if physics else None)
    if physics:
        laid, main = phys.treat(np.where(valid, wall, np.nan), events, plane, route["pitch_mm"],
                                mix, rest, rule, save=True)
    else:
        laid = expected
    actual = wall + laid
    second = scan(actual, noise, 43)
    measured_delta = plane-second
    fixes, extra, repair = correction(measured_delta, plane-first-expected, noise, limit, constant)
    timing = playback(events, fixes, TILES)
    if physics:
        extra, patches = phys.treat(actual, fixes, plane, repair["pitch_mm"], mix, rest, rule, save=True)
        records = {(stage, rec["k"]): rec for stage, group in ((1, main), (3, patches)) for rec in group}
        phys.animate(timing, records, rest, rule)
    residual = plane-actual
    before = metrics(residual, laid)
    after = metrics(residual-extra, laid+extra)

    def error(measured, truth):
        return round(float(np.nanpercentile(abs(measured-truth), 95)), 3)
    return dict(nx=wall.shape[1], ny=wall.shape[0], cell=CELL, mix=mix, tiles=TILES, **timing,
                target=encode(target), relief=encode(first), truth=encode(wall),
                check=encode(measured_delta), plane=plane, noise=noise,
                scanError=error(first, wall), rescanError=error(second, actual),
                planned=volume(target), area=plan["area_m2"], peak=plan["t_max_mm"],
                pitches=[route["pitch_mm"], repair["pitch_mm"]], strokes=route["n_strokes"],
                passes=route["n_passes"], scores=scores, selected=picked,
                before=before, after=after, extra=volume(extra),
                wait=route["wait_s"] + (repair["wait_s"] + tr.DEFAULT_SET_MIN*60 if fixes else 0))
