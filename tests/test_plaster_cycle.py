"""Simulated scans and material replay with no controller or hardware."""
import base64
import unittest

import numpy as np
from fastapi.testclient import TestClient

from apps.web.server import create_app
from experiments.sim import plaster_cycle as model
from experiments.sim import plaster_motion as motion


def grid(d, key):
    raw = base64.b64decode(d[key])
    return np.frombuffer(raw, "<i2").reshape(d["ny"], d["nx"])


class Captures(unittest.TestCase):
    def test_noise_and_missing_cells(self):
        surface = model.sample_wall()[0].copy()
        surface[115:265, 300:400] = np.nan
        np.testing.assert_equal(model.scan(surface, 0, 0), surface)
        a = model.scan(surface, .4, 0)
        np.testing.assert_equal(np.isnan(a), np.isnan(surface))
        np.testing.assert_equal(a, model.scan(surface, .4, 0))
        self.assertGreater(np.nanstd(a-model.scan(surface, .4, 1)), .05)
        self.assertGreater(np.nanstd(model.scan(surface, 1., 0)-surface), np.nanstd(a-surface))

    def test_no_repair_on_excess_or_disagreement(self):
        a = np.ones((420, 500))
        for measured, predicted in ((-a, a), (a, -a), (a*.05, a*.05)):
            rows, extra, _ = model.correction(measured, predicted, .4, 10, False)
            self.assertFalse(rows)
            self.assertEqual(0, np.count_nonzero(extra))
        rows, extra, _ = model.correction(a, a, .4, 10, False)
        self.assertTrue(rows)
        self.assertTrue(np.all((extra > 0) & (extra <= 1)))

    def test_band_guard(self):
        self.assertTrue(model.worsens(np.array([.01, .01, 2.]), .7))
        self.assertTrue(model.worsens(np.array([.1, np.nan]), .3))
        self.assertFalse(model.worsens(np.array([.6, .7, np.nan]), .5))


class WallCycle(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with TestClient(create_app("localhost", with_robot=False, sim="wall")) as client:
            response = client.get("/rawshan/api/plaster-sim/cycle?auto=true&opening=true")
            response.raise_for_status()
            cls.d = response.json()

    def test_auto_selection(self):
        d = self.d
        self.assertEqual({(s["width"], s["speed"]) for s in d["scores"]},
                         {(w, v) for w in (40, 60, 100) for v in (60, 100, 140)})
        top = max(s["within"] for s in d["scores"])
        self.assertGreaterEqual(d["selected"]["within"], top-.35)
        self.assertEqual(d["selected"]["seconds"]+d["selected"]["wait"],
                         min(s["seconds"]+s["wait"] for s in d["scores"] if s["within"] >= top-.35))
        self.assertGreater(d["scanError"], 0)
        self.assertGreater(d["rescanError"], 0)
        self.assertGreater(d["extra"], 0)
        self.assertLess(d["after"]["missing"], d["before"]["missing"])

    def test_timeline(self):
        d = self.d
        frames = d["frames"]
        self.assertTrue(0 < d["jointLoad"] <= 100)
        self.assertEqual(0, frames[0][0])
        self.assertTrue(np.all(np.diff([r[0] for r in frames]) > 0))
        self.assertTrue(np.all(np.diff([r[0] for r in d["events"]]) > 0))
        self.assertEqual(d["events"][-1][0], frames[-1][0])
        by_time = {f[0]: f[1:] for f in frames}
        tiles = {0: [], 2: []}
        for t,x,y,X,Y,mm,k,stage,tile in d["events"]:
            self.assertGreater(t, d["stages"][stage])
            f = by_time[t]
            if tile >= 0:
                tiles[stage].append(tile)
                self.assertEqual(mm, 0)
                expected = motion.flange(X, Y, True)
            elif mm:
                self.assertIn(stage, (1, 3))
                expected = motion.flange(X, (y+Y)/2, False)
            else:
                continue
            self.assertLess(np.linalg.norm(np.subtract(f[6:9], expected)), .01)
        self.assertEqual(tiles[0], list(range(16)))
        self.assertEqual(tiles[0], tiles[2])

    def test_replay_and_second_capture(self):
        d = self.d
        wall = grid(d, "truth")
        # The physical opening is 200 x 300 mm. The fill planner also excludes
        # an 8 mm rim from both application and rescan.
        self.assertEqual(int((wall == -32768).sum()), 15000)
        np.testing.assert_equal(grid(d, "relief") == -32768, wall == -32768)
        valid = grid(d, "target") != -32768
        self.assertEqual(int((~valid).sum()), 108*158)
        self.assertTrue(np.all(~valid[111:269, 296:404]))
        np.testing.assert_equal(grid(d, "check") != -32768, valid)
        laid = np.zeros_like(wall, dtype=float)
        for step, name in [(1, "before"), (3, "after")]:
            for t,x,y,X,Y,mm,k,stage,tile in d["events"]:
                if mm and stage == step:
                    laid[y:Y, min(x,X):max(x,X)] += mm
            self.assertAlmostEqual(d[name]["deposited"], model.volume(laid[valid]), places=4)
            if step == 1:
                actual = np.where(valid, wall/100+laid, np.nan)
                measured = model.scan(actual, d["noise"], 43)
                np.testing.assert_allclose(d["plane"]-measured[valid], grid(d, "check")[valid]/100, atol=.011)
        self.assertAlmostEqual(d["after"]["deposited"]-d["before"]["deposited"], d["extra"], delta=.00011)

    def test_isolation_and_inputs(self):
        real = create_app("localhost", with_robot=False)
        self.assertFalse(any("plaster-sim" in r.path for r in real.routes))
        with TestClient(create_app("localhost", with_robot=False, sim="hood")) as client:
            for field in ("speed=0", "noise=nan", "width=200", "limit=-1"):
                self.assertEqual(422, client.get("/rawshan/api/plaster-sim/cycle?"+field).status_code)
