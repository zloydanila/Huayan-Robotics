"""Conservative wet-film experiment on a vertical grid, lengths in mm, time in s.

The coefficients are demonstration presets, not measured mortar properties.
Rows increase upward. Only the current lift can flow or be cut by the blade.
"""
import math
from itertools import groupby

import numpy as np

from experiments.sim.plaster_preview import encode

# yield thickness, lateral mobility, downward mobility, setting time constant
MIXES = {"stiff": (8., .045, .032, 38.), "normal": (5., .095, .115, 64.),
         "soft": (2., .145, .24, 92.)}
REST = (15, 45, 90)


def litres(h, cell):
    return float(np.nansum(h))*cell**2/1e6


def settle(base, fresh, valid, cell, mix, seconds, support=None):
    """Finite-volume relaxation. Dry edges reflect lateral flow, free lips drain."""
    threshold, mobility, gravity, tau = MIXES[mix]
    # Integrate the exponential decay of mobility over the open period.
    exposure = tau*(1-math.exp(-seconds/tau))
    # Keep the four diffusion weights plus the downward flux below unity.
    count = max(1, math.ceil(exposure*mobility*2/(.145*cell)), math.ceil(exposure/5))
    dt = exposure/count
    wet = np.where(valid, fresh, 0.).astype(float)
    bed = np.where(valid, base, 0.)
    loss = 0.
    down = np.zeros_like(valid)
    down[1:] = valid[:-1]
    neighbours = [((slice(1, None), slice(None)), (slice(None, -1), slice(None))),
                  ((slice(None), slice(1, None)), (slice(None), slice(None, -1)))]
    for _ in range(count):
        surface = bed+wet
        delta = np.zeros_like(wet)
        for a,b in neighbours:
            # Pressure moves material down the surface gradient, including across strips.
            flux = (surface[a]-surface[b])*(mobility*dt*2/cell)
            # Each of the four faces can export at most 15% of its donor.
            flux = np.clip(flux, -.15*wet[b], .15*wet[a])
            flux *= valid[a] & valid[b]
            delta[a] -= flux
            delta[b] += flux
        # The yield threshold arrests gravity on thin deposits. No wrap at the foot.
        fall = np.minimum(.35*wet, gravity*dt/cell*np.maximum(wet-threshold, 0.)**2/10)
        if support is not None:
            fall[0, support] = 0.  # a finished patch underneath is not a free edge
        delta -= fall
        delta[:-1] += fall[1:]*down[1:]
        loss += float(fall[~down].sum())
        wet += delta
    return wet, loss*cell**2/1e6


def screed(base, wet, plane, valid, cell):
    """One upward stroke. Carry the bead only along connected columns of wall."""
    out = wet.copy()
    bead = np.zeros(wet.shape[1])
    waste = moved = 0.
    for y in range(len(out)):
        ok = valid[y]
        waste += float(bead[~ok].sum())
        bead[~ok] = 0
        capacity = np.where(ok, np.maximum(plane-base[y], 0.), 0.)
        cut = .89*np.maximum(0., out[y]-capacity)
        bead += cut
        fill = np.minimum(bead, .89*np.maximum(0., capacity-out[y]))
        out[y] += fill-cut
        bead -= fill
        moved += float(fill.sum())
    factor = cell**2/1e6
    return out, (waste+float(bead.sum()))*factor, moved*factor


def finish(base, raw, plane, cell, mix, seconds, rule, pitch, support=None):
    """Spread each pass into a ridged fan, settle, then optionally draw a blade."""
    valid = np.isfinite(base)
    fresh = np.where(valid, raw, 0.)
    # Residual ribbing after overlap. Normalise each band by column, including clipped edges.
    period = max(1, round(pitch/cell))
    shape = 1-.105*np.cos(2*np.pi*(np.arange(period)+.5)/period)
    wet = np.zeros_like(fresh)
    for start in range(0, len(wet), period):
        lo, hi = max(start, 0), min(start+period, len(wet))
        if hi <= lo:
            continue
        band = fresh[lo:hi]
        profiled = band*shape[lo-start:hi-start, None]
        total = profiled.sum(axis=0)
        wet[lo:hi] = profiled*np.divide(band.sum(axis=0), total, out=np.zeros_like(total), where=total>0)
    settled, lost = settle(base, wet, valid, cell, mix, seconds, support)
    result, removed, reused = (screed(base, settled, plane, valid, cell) if rule
                               else (settled, 0., 0.))
    feed = litres(fresh, cell)
    retained = litres(result, cell)
    if abs(feed-retained-lost-removed) > 1e-7 or np.min(result) < -1e-8:
        raise ValueError("Нарушен баланс раствора")
    return result, wet, settled, dict(feed=feed, retained=retained, lost=lost, removed=removed, reused=reused)


def treat(bed, events, plane, pitch, mix, seconds, rule, save=False):
    """Material snapshots for each completed pass. Earlier lifts are set."""
    valid = np.isfinite(bed)
    total = np.where(valid, 0., np.nan)
    records = []
    for k, group in groupby(events, key=lambda e: e[6]):
        fresh = np.zeros_like(total)
        for _, x, y, X, Y, mm, _ in group:
            if mm:
                fresh[y:Y, min(x,X):max(x,X)] += mm
        result, wet, settled, balance = finish(bed+total, fresh, plane, 2, mix, seconds, rule, pitch)
        if save:
            records.append(dict(k=k, balance=balance, wet=encode(total+wet),
                                settled=encode(total+settled), final=encode(total+result)))
        total += result
    return total, records


def animate(timing, records, seconds, rule):
    """Insert rest and blade intervals without interpolating the arm across a pause."""
    rows, frames = timing["events"], timing["frames"]
    output, poses, phases = [], [], []
    shift = cursor = 0
    original = timing["stages"]
    starts = list(original)
    for i, row in enumerate(rows):
        t, k, stage = row[0], row[6], row[7]
        while cursor < len(frames) and frames[cursor][0] <= t:
            frame = frames[cursor]
            poses.append([round(frame[0]+shift, 6), *frame[1:]])
            cursor += 1
        output.append([round(t+shift, 6), *row[1:]])
        if stage not in (1, 3) or not k or (i+1 < len(rows) and rows[i+1][6:8] == [k, stage]):
            continue
        entry = records[stage, k]
        begin = output[-1][0]
        for kind, duration in (("flow", seconds), ("blade", 8.4 if rule else 0)):
            if not duration:
                continue
            shift += duration
            end = round(t+shift, 6)
            output.append([end, 0, 0, 0, 0, 0, k, stage, -1, kind, len(phases)])
            poses.append([end, *poses[-1][1:]])
            for j in range(stage+1, len(starts)):
                starts[j] += duration
        phases.append(dict(start=begin, settledAt=round(begin+seconds, 6), end=output[-1][0],
                           stage=stage, **entry))
    timing.update(events=output, frames=poses, stages=[round(t, 6) for t in starts], material=phases)
