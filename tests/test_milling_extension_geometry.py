"""Расширение границ по измерениям. Ни подключения руки, ни создания плана движения."""
import copy
import json
from types import SimpleNamespace
import unittest

import numpy as np

from rawshan.processes.milling import scan_extension as E


def measured():
    corners = [[0, 0, .1], [100, 0, 0], [0, 80, 0], [100, 80, -.4]]
    x, y = np.arange(0., 101., 5.), np.arange(0., 81., 5.)
    support = np.zeros((len(y), len(x)), bool)
    support[[0, -1]] = True
    support[:, [0, -1]] = True
    s = SimpleNamespace(corners=corners, x=x, y=y, cut_support=support, ucs=[0.]*6,
                        start_pose=[50., 40., 150., 0., 0., 0.], poses=[], extension_rounds=0,
                        fp=np.array([[10., 10.], [90., 70.]]))
    axis = list(range(-20, 141, 5))
    fit = dict(status="preview", inside_ucs=False, bounds=[0., 0., 100., 80.], delta=[0., 10.],
               grid=dict(x=axis, y=axis, mask=["1" * len(axis) for _ in axis]))
    return s, fit


def flat_plan(s, fit):
    grid = fit["grid"]
    return E.propose(s, fit, np.zeros((len(grid["y"]), len(grid["x"]))))


def mark(fit, x, y, code):
    grid = fit["grid"]
    i, j = grid["x"].index(x), grid["y"].index(y)
    row = grid["mask"][j]
    grid["mask"][j] = row[:i] + code + row[i+1:]


class GeometryTest(unittest.TestCase):
    def test_only_new_points_no_heights_and_no_mutation(self):
        for delta, ids, far in (([0, 10], [4, 3], [100., 93.]),
                                ([10, 0], [2, 4], [113., 80.]),
                                ([10, 10], [2, 4, 3], [113., 93.])):
            s, fit = measured()
            fit["delta"] = delta
            original = copy.deepcopy((s.corners, fit))
            out = flat_plan(s, fit)
            self.assertEqual(out["status"], "touch")
            self.assertEqual([t["n"] for t in out["targets"]], ids)
            self.assertTrue(all(set(t) == {"n", "xy"} and len(t["xy"]) == 2 for t in out["targets"]))
            self.assertEqual(next(t["xy"] for t in out["targets"] if t["n"] == 4), far)
            self.assertEqual((s.corners, fit), original)
            json.dumps(out, allow_nan=False)

    def test_original_drawing_already_outside_without_translation(self):
        s, fit = measured()
        s.corners[2][1] = s.corners[3][1] = 65.
        fit["delta"] = [0., 0.]
        out = flat_plan(s, fit)
        self.assertEqual(out["status"], "touch")
        self.assertEqual(out["targets"][0], dict(n=4, xy=[100., 83.]))

    def test_skew_preserves_rays_and_opposite_edge(self):
        old = np.array([[0, 0], [100, 0], [1, 80], [102, 80.5]])
        corners, _ = E.extend_corners(old, [5., 5., 95., 90.])
        np.testing.assert_array_equal(corners[:2], old[:2])
        for a,b in ((0,2), (1,3), (2,3)):
            u = old[b] - old[a]
            v = np.subtract(corners[b], corners[a])
            self.assertAlmostEqual(u[0]*v[1] - u[1]*v[0], 0.)

    def test_toward_origin_oversize_or_bad_corners_do_not_generate_targets(self):
        for change in ([-5, 10], [10, -5], [0, 0], [100, 0], [0, 60], [0, 1.5]):
            s, fit = measured()
            fit["delta"] = change
            out = flat_plan(s, fit)
            self.assertEqual((out["status"], out["targets"], out["extra"]), ("blocked", [], []))
        for bad in (None, [5, 80, 0], [float("inf"), 80, 0]):
            s, fit = measured()
            s.corners[3] = bad
            self.assertEqual(flat_plan(s, fit)["status"], "blocked")

    def test_edges_in_added_strip_cut_or_near_contacts_forbid_touch(self):
        for x,y in ((50,85), (100,30), (-5,95)):
            for code in ("2","3"):
                s, fit = measured()
                mark(fit, x, y, code)
                self.assertEqual(flat_plan(s, fit)["status"], "blocked")

    def test_empty_needs_two_distinct_views_weak_needs_one(self):
        for code, count in (("0",2), ("4",1)):
            s, fit = measured()
            mark(fit, 50, 85, code)
            s.poses = [[50,85,150,0,0,0]]
            out = flat_plan(s, fit)
            self.assertEqual(out["status"], "rescan")
            self.assertEqual(len(out["extra"]), count)
            seen = np.array([[t["x"], t["y"]] for t in out["extra"]])
            self.assertEqual(len(np.unique(seen, axis=0)), count)
            self.assertTrue(np.all(np.linalg.norm(seen-[50,85], axis=1) >= 3))
            self.assertTrue(np.all(np.abs(seen-[50,85]) <= .45*.7*(s.fp[1]-s.fp[0])))

    def test_limited_attempts_overlap_and_visibility(self):
        for reason in ("rounds", "no_fp", "small", "unknown"):
            s, fit = measured()
            mark(fit, 50, 85, "0")
            if reason == "rounds":
                s.extension_rounds = E.MAX_ROUNDS
            elif reason == "no_fp":
                s.fp = None
            elif reason == "small":
                s.fp[1] = s.fp[0] + 1
            else:
                fit["grid"]["mask"] = [row.replace("1", "4") for row in fit["grid"]["mask"]]
            self.assertEqual(flat_plan(s, fit)["status"], "blocked")
