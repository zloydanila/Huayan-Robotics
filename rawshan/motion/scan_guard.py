"""Look-ahead obstacle guard for a running wall scan / dry run.

The scan only moves right and up from the corner the operator chose, in steps smaller than
the camera frame (~12 cm across, ~8 cm up vs a ~35 x 22 cm frame at 26 cm), so the wall the
camera is about to move over is already in the picture. This guard watches the depth picture
in a 3 x 3 grid of tiles and stops the scan BEFORE the step when one tile shows

  * "near":  something at least GUARD_PROTRUDE_MM nearer than the wall (a pipe, a box, a
             radiator). Smaller things (sockets, plinths, trims, a few cm) are just relief
             and are scanned like the rest;
  * "blind": the tile has lost its depth although at the start of the scan it was seen --
             the Ferret measures nothing nearer than ~17 cm (JOG_STOP_MM), so a pipe sticking
             out 10+ cm at a 26 cm stand-off shows up as a HOLE, not as a near point. The
             baseline per tile is taken at the start (the operator has looked at that spot),
             so the projector's usual shadow band at a frame edge doesn't count.

The standoff_safety full-frame check (anything 15 cm nearer than the wall) stays as it is;
this one is stricter and also sees what the sensor can't measure.
Pure numpy: depth in, verdict out -- tests feed synthetic depth.
"""
from typing import Optional

import numpy as np

GUARD_PROTRUDE_MM = 60.0     # nearer than the wall by this much -> stop
GUARD_TILES = 3              # 3 x 3 tiles over the depth picture
GUARD_PERCENTILE = 2.0       # "nearest" point of a tile: low percentile, not the bare min (glitch pixels)
GUARD_MIN_VALID = 0.30       # a tile with less valid depth than this can't vote "near"
GUARD_BLIND_DROP = 0.40      # valid share fell by this much against the baseline -> "blind"
GUARD_BLIND_BELOW = 0.50     # ... and is now below this
GUARD_BASELINE_FRAMES = 8    # frames near the stand-off distance averaged into the baseline
GUARD_BASELINE_TOL_MM = 60.0 # a baseline frame must be this close to the target distance
GUARD_CONFIRM_FRAMES = 3     # the same finding this many frames in a row (noise, one bad frame)
GUARD_SUBSAMPLE = 4          # every 4th pixel each way: ~64k of 1M -- runs in the 30 Hz control loop

_ROW = ("вверху", "посередине", "внизу")
_COL = ("слева", "в центре", "справа")


def tile_stats(depth_mm: np.ndarray, tiles: int = GUARD_TILES):
    """[(valid share, nearest mm or None)] per tile, row by row (row 0 = top of the picture)."""
    depth_mm = depth_mm[::GUARD_SUBSAMPLE, ::GUARD_SUBSAMPLE]
    h, w = depth_mm.shape[:2]
    out = []
    for r in range(tiles):
        for c in range(tiles):
            t = depth_mm[r * h // tiles:(r + 1) * h // tiles, c * w // tiles:(c + 1) * w // tiles]
            valid = t[t > 0]
            share = valid.size / max(t.size, 1)
            out.append((share, float(np.percentile(valid, GUARD_PERCENTILE)) if valid.size else None))
    return out


def where_words(tile: int, tiles: int = GUARD_TILES) -> str:
    r, c = divmod(tile, tiles)
    if tiles != 3:
        return f"участок {r + 1}-{c + 1}"
    return "в центре" if (r, c) == (1, 1) else f"{_ROW[r]} {_COL[c]}".replace("посередине ", "")


class ScanGuard:
    """Feed every depth frame of a running scan into update(); it returns None or a finding
    dict(kind 'near'|'blind', tile, text) once the same finding held GUARD_CONFIRM_FRAMES frames."""

    def __init__(self, target_mm: float, protrude_mm: float = GUARD_PROTRUDE_MM):
        self.target_mm = float(target_mm)
        self.protrude_mm = float(protrude_mm)
        self._base = []           # valid shares of the baseline frames
        self.baseline: Optional[list] = None
        self._streak_key, self._streak = None, 0

    def update(self, depth_mm: np.ndarray, wall_mm: Optional[float]):
        if wall_mm is None:
            return None             # no wall at the centre: the standoff logic / other checks handle it
        stats = tile_stats(depth_mm)
        if self.baseline is None:
            if abs(wall_mm - self.target_mm) <= GUARD_BASELINE_TOL_MM:
                self._base.append([s for s, _ in stats])
                if len(self._base) >= GUARD_BASELINE_FRAMES:
                    self.baseline = list(np.mean(self._base, axis=0))
        finding = None
        for i, (share, near) in enumerate(stats):
            if share >= GUARD_MIN_VALID and near is not None and near < wall_mm - self.protrude_mm:
                finding = dict(kind="near", tile=i, mm=wall_mm - near)
                break
        if finding is None and self.baseline is not None:
            for i, (share, _) in enumerate(stats):
                if share < GUARD_BLIND_BELOW and self.baseline[i] - share >= GUARD_BLIND_DROP:
                    finding = dict(kind="blind", tile=i, mm=None)
                    break
        key = None if finding is None else (finding["kind"], finding["tile"])
        if key is None or key != self._streak_key:
            self._streak_key, self._streak = key, (0 if key is None else 1)
        else:
            self._streak += 1
        if finding is None or self._streak < GUARD_CONFIRM_FRAMES:
            return None
        where = where_words(finding["tile"])
        if finding["kind"] == "near":
            finding["text"] = (f"на картинке {where} выступ ~{finding['mm'] / 10:.0f} см от стены "
                               f"(порог {self.protrude_mm / 10:.0f} см)")
        else:
            finding["text"] = (f"на картинке {where} пропала глубина -- возможно, препятствие ближе 17 см "
                               "к камере (камера его не меряет)")
        return finding
