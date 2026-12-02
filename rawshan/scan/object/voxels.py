"""What the robot knows about the space around the object: a voxel grid in the robot base (mm).

    UNKNOWN  never looked at
    EMPTY    looked at, nothing came back within the sensor's range -- for COVERAGE only: a dark / shiny
             surface can return nothing, so this is never treated as free space to move in
    FREE     a ray with a return passed through it: really empty -- the arm may move here
    PART     a surface of the object
    TABLE    the table (or whatever the object lies on), within TABLE_BAND_MM of its plane

The FRONTIER (what is still to be scanned) = UNKNOWN or EMPTY voxels touching the part AND touching looked-at
space (free / empty). Under a seen surface (inside the part) the unknowns touch the part only -- not frontier.
When the top of a part ends, the frontier runs down its side: a view from the side sees it ("turn around the
edge"). EMPTY next to the part stays frontier: a ray from above that grazes a side wall and returns nothing
(the table out of range) runs through voxels that hold the wall -- counting them as seen lost a whole side
in the simulation (2026-12-02). What really is air is dropped by `tries`: a voxel two views aimed at and got
nothing from is given up. Dense numpy arrays; the grid grows when the object turns out bigger (grow_to). For a whole car
(metres) this is the class to swap for a chunked / hashed grid -- same methods.
"""
import numpy as np

UNKNOWN, EMPTY, FREE, PART, TABLE = 0, 1, 2, 3, 4
_N26 = [(i, j, k) for i in (-1, 0, 1) for j in (-1, 0, 1) for k in (-1, 0, 1) if (i, j, k) != (0, 0, 0)]


def _shift(m, d):
    """m shifted by the integer offset d (3,), zeros where it came from outside."""
    out = np.zeros_like(m)
    src = tuple(slice(max(0, -o), m.shape[a] - max(0, o)) for a, o in enumerate(d))
    dst = tuple(slice(max(0, o), m.shape[a] - max(0, -o)) for a, o in enumerate(d))
    out[dst] = m[src]
    return out


def _grow1(m, axis: int):
    """m | m shifted +-1 along one axis (in slices, no temporaries of the whole grid beyond one copy)."""
    out = m.copy()
    n = m.shape[axis]
    if n > 1:
        a = [slice(None)] * m.ndim
        b = [slice(None)] * m.ndim
        a[axis], b[axis] = slice(1, n), slice(0, n - 1)
        out[tuple(a)] |= m[tuple(b)]
        out[tuple(b)] |= m[tuple(a)]
    return out


def dilate26(m):
    """Every voxel and its 26 neighbours: the 3x3x3 cube, separably (3 passes, not 26 shifts)."""
    out = m
    for axis in range(m.ndim):
        out = _grow1(out, axis)
    return out


def dilate_box(m, r: int):
    """Dilation by a (2r+1)^n box (cube / square): r steps of +-1 along every axis."""
    out = m
    for axis in range(m.ndim):
        for _ in range(r):
            out = _grow1(out, axis)
    return out if out is not m else m.copy()


class VoxelGrid:
    def __init__(self, lo, hi, res: float = 10.0):
        self.res = float(res)
        self.lo = np.floor(np.asarray(lo, dtype=float) / self.res) * self.res
        shape = np.maximum(1, np.ceil((np.asarray(hi, dtype=float) - self.lo) / self.res).astype(int))
        self.s = np.zeros(tuple(shape), dtype=np.uint8)
        self.tries = np.zeros(tuple(shape), dtype=np.uint8)   # views that aimed at an unknown voxel and got nothing
        self.hit = np.zeros(tuple(shape), dtype=np.uint8)     # frames that saw a PART surface in the voxel
        self.miss = np.zeros(tuple(shape), dtype=np.uint8)    # frames whose rays went through it (PART)

    @property
    def hi(self):
        return self.lo + np.array(self.s.shape) * self.res

    # --- indexing -----------------------------------------------------------------------------

    def index(self, pts):
        """(N, 3) mm -> (ijk (N, 3) int, inside (N,) bool)."""
        ijk = np.floor((np.asarray(pts, dtype=float) - self.lo) / self.res).astype(np.int64)
        inside = np.all((ijk >= 0) & (ijk < np.array(self.s.shape)), axis=-1)
        return ijk, inside

    def center(self, ijk):
        return self.lo + (np.asarray(ijk, dtype=float) + 0.5) * self.res

    def state_at(self, pts):
        """States at points; outside the grid -> UNKNOWN."""
        ijk, inside = self.index(pts)
        out = np.full(len(ijk), UNKNOWN, dtype=np.uint8)
        q = ijk[inside]
        out[inside] = self.s[q[:, 0], q[:, 1], q[:, 2]]
        return out

    def grow_to(self, lo, hi):
        """Make the grid cover [lo, hi] too, keeping what is known."""
        lo = np.minimum(self.lo, np.floor(np.asarray(lo, dtype=float) / self.res) * self.res)
        hi = np.maximum(self.hi, np.asarray(hi, dtype=float))
        if np.allclose(lo, self.lo) and np.allclose(hi, self.hi):
            return False
        shape = np.ceil((hi - lo) / self.res).astype(int)
        off = np.round((self.lo - lo) / self.res).astype(int)
        sl = tuple(slice(o, o + n) for o, n in zip(off, self.s.shape))
        for name in ("s", "tries", "hit", "miss"):
            a = np.zeros(tuple(shape), np.uint8)
            a[sl] = getattr(self, name)
            setattr(self, name, a)
        self.lo = lo
        return True

    # --- what a frame tells ---------------------------------------------------------------------

    def _march(self, origin, dirs, t0, t1):
        """Sample points along rays origin + dirs * t, t in [t0, t1] (per ray arrays), every res/2:
        (positions (N, K, 3), t (N, K), valid (N, K))."""
        step = self.res * 0.5
        t0, t1 = np.broadcast_to(t0, len(dirs)).astype(float), np.broadcast_to(t1, len(dirs)).astype(float)
        K = int(np.ceil(max(1e-9, float((t1 - t0).max())) / step)) + 1
        t = t0[:, None] + np.arange(K)[None, :] * step
        valid = t <= t1[:, None]
        pos = np.asarray(origin, dtype=float)[None, None, :] + dirs[:, None, :] * t[..., None]
        return pos, t, valid

    def mark_free(self, origin, ends, keep_mm: float = None):
        """Rays from origin to the measured points: everything up to keep_mm before the point is FREE (a
        PART / TABLE voxel crossed is not cleared: rays grazing a wall would wipe it -- tried 02.12; a PART
        voxel only counts a "miss"). Phantoms are told apart by how many frames saw them (model.py)."""
        if len(ends) == 0:
            return
        keep = 2.0 * self.res if keep_mm is None else keep_mm
        v = np.asarray(ends, dtype=float) - origin
        L = np.linalg.norm(v, axis=1)
        ok = L > keep + self.res
        if not ok.any():
            return
        dirs = v[ok] / L[ok, None]
        pos, _, valid = self._march(origin, dirs, 0.0, L[ok] - keep)
        ijk, inside = self.index(pos[valid])
        q = ijk[inside]
        cur = self.s[q[:, 0], q[:, 1], q[:, 2]]
        sel = cur <= FREE
        self.s[q[sel, 0], q[sel, 1], q[sel, 2]] = FREE
        through = np.unique(q[cur == PART], axis=0)
        if len(through):
            i, j, k = through[:, 0], through[:, 1], through[:, 2]
            self.miss[i, j, k] = np.minimum(self.miss[i, j, k].astype(int) + 1, 255)

    def mark_empty(self, origin, dirs, t0: float, t1: float):
        """Rays that returned nothing in [t0, t1]: unknown voxels along them become EMPTY (coverage only)."""
        if len(dirs) == 0:
            return
        pos, _, valid = self._march(origin, np.asarray(dirs, dtype=float), t0, t1)
        ijk, inside = self.index(pos[valid])
        q = ijk[inside]
        cur = self.s[q[:, 0], q[:, 1], q[:, 2]]
        sel = cur == UNKNOWN
        self.s[q[sel, 0], q[sel, 1], q[sel, 2]] = EMPTY

    def mark_surface(self, pts, state: int):
        """One frame's surface points: those voxels are `state`; PART voxels count one more frame that saw them."""
        ijk, inside = self.index(pts)
        q = ijk[inside]
        if state == PART and len(q):
            q = np.unique(q, axis=0)
            i, j, k = q[:, 0], q[:, 1], q[:, 2]
            self.hit[i, j, k] = np.minimum(self.hit[i, j, k].astype(int) + 1, 255)
        self.s[q[:, 0], q[:, 1], q[:, 2]] = state

    # --- what is left to see ------------------------------------------------------------------

    def frontier(self, max_tries: int = 2, part=None):
        """Unknown / empty voxels touching the part (all PART voxels, or the mask `part`: THE part) and touching
        looked-at space, not given up on (bool grid)."""
        unk = (self.s == UNKNOWN) | (self.s == EMPTY)
        near_part = dilate26(self.s == PART if part is None else part)
        near_seen = dilate26((self.s == FREE) | (self.s == EMPTY))
        return unk & near_part & near_seen & (self.tries < max_tries)

    def visible(self, T_base_cam, dirs_cam, t0: float, t1: float, target):
        """Flat indices of `target` voxels a camera at T_base_cam would see along its rays (in [t0, t1],
        each ray stopping at the first PART / TABLE voxel). Optimistic: unknown voxels do not block."""
        R, o = np.asarray(T_base_cam)[:3, :3], np.asarray(T_base_cam)[:3, 3]
        dirs = np.asarray(dirs_cam) @ R.T
        pos, _, valid = self._march(o, dirs, t0, t1)
        ijk, inside = self.index(pos.reshape(-1, 3))
        inside &= valid.reshape(-1)
        flat = np.full(len(ijk), -1, dtype=np.int64)
        q = ijk[inside]
        flat[inside] = np.ravel_multi_index((q[:, 0], q[:, 1], q[:, 2]), self.s.shape)
        flat = flat.reshape(valid.shape)
        st = np.where(flat >= 0, self.s.reshape(-1)[np.maximum(flat, 0)], UNKNOWN)
        blocked = (st == PART) | (st == TABLE)
        first = np.where(blocked.any(axis=1), blocked.argmax(axis=1), blocked.shape[1])
        before = np.arange(blocked.shape[1])[None, :] < first[:, None]
        cand = flat[before & (flat >= 0)]
        if cand.size == 0:
            return cand
        hit = target.reshape(-1)[cand]
        return np.unique(cand[hit])
