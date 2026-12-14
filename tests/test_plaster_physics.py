"""Conservation, wet edges, timing and work ownership. Simulation only."""
import base64
import unittest

import numpy as np
from fastapi.testclient import TestClient

from apps.web.server import create_app
from experiments.sim import plaster_physics as phys
from experiments.sim import plaster_whole as wall
from experiments.sim.plaster_cycle import cycle, scan


def decode(encoded, height, width):
    a = np.frombuffer(base64.b64decode(encoded), "<i2").reshape(height, width)
    return np.where(a == -32768, np.nan, a/100.)


class Material(unittest.TestCase):
    def test_flow_and_gravity(self):
        base = np.zeros((60, 35))
        wet = base.copy()
        wet[25:36, 12:23] = 14.
        valid = np.ones_like(wet, bool)
        centres = []
        for mix in ("stiff", "normal", "soft"):
            out, loss = phys.settle(base, wet, valid, 2, mix, 45)
            self.assertGreaterEqual(out.min(), 0.)
            self.assertGreater(out[:, 11].sum(), 0.)
            self.assertAlmostEqual(phys.litres(wet, 2), phys.litres(out, 2)+loss)
            centres.append(np.average(np.arange(len(out)), weights=out.sum(axis=1)))
        self.assertTrue(30 > centres[0] > centres[1] > centres[2])

    def test_no_flow_across_opening_and_mass(self):
        base = np.zeros((30, 30))
        base[10:12, :] = np.nan
        wet = np.zeros_like(base)
        wet[12:] = 14
        for mix in phys.MIXES:
            for rule in (False, True):
                result, fresh, settled, ledger = phys.finish(base, wet, 8, 2, mix, 90, rule, 14)
                self.assertGreater(ledger["lost"], 0)
                self.assertAlmostEqual(ledger["feed"], ledger["lost"]+ledger["removed"]+ledger["retained"])
                self.assertAlmostEqual(phys.litres(fresh, 2), phys.litres(wet, 2))
                self.assertEqual(bool(ledger["removed"]), rule)
                for grid in (fresh, settled, result):
                    self.assertGreaterEqual(float(grid.min()), 0)
                    self.assertEqual(float(grid[:12].sum()), 0)

    def test_blade_only_moves_fresh_mix_up_connected_wall(self):
        bed = np.array([0., 0., np.nan, 0., 12.])[:,None]
        wet = np.array([16., 3., 0., 3., 0.])[:,None]
        result, waste, reused = phys.screed(bed, wet, 6, np.isfinite(bed), 2)
        self.assertGreater(result[1, 0], 3)
        self.assertLess(result[0, 0], 16)
        self.assertEqual(result[3, 0], 3)
        self.assertEqual(result[4, 0], 0)
        self.assertGreater(reused, 0)
        self.assertAlmostEqual(phys.litres(wet, 2), phys.litres(result, 2)+waste)

    def test_rescan_sees_finished_layer(self):
        d = cycle(mix="normal", opening=True)
        shape = (d["ny"], d["nx"])
        main = [p for p in d["material"] if p["stage"] == 1]
        self.assertEqual(main[-1]["end"], d["stages"][2])
        for rows in (d["frames"], d["events"]):
            self.assertTrue(all(b[0]>a[0] for a,b in zip(rows, rows[1:])))
        self.assertEqual(d["frames"][-1][0], d["events"][-1][0])
        predicted = decode(d["truth"], *shape)+decode(main[-1]["final"], *shape)
        measured = scan(predicted, d["noise"], 43)
        np.testing.assert_allclose(d["plane"]-measured, decode(d["check"], *shape), atol=.016)
        kept = sum(p["balance"]["retained"] for p in d["material"])
        self.assertAlmostEqual(kept, d["after"]["deposited"], delta=.0001)
        for p in d["material"]:
            self.assertAlmostEqual(p["settledAt"]-p["start"], 45)
            self.assertAlmostEqual(p["end"]-p["settledAt"], 8.4)


class WholeWall(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.d = wall.whole()

    def test_exclusive_ownership_and_openings(self):
        d = self.d
        self.assertEqual(len(d["stops"]), 17)
        count = np.zeros((d["ny"], d["nx"]), int)
        feed = 0.
        for s in d["stops"]:
            for _,x,y,X,Y,mm,action in d["events"][s["first"]:s["last"]]:
                if action == "apply":
                    count[s["y"]+y:s["y"]+Y, s["x"]+min(x,X):s["x"]+max(x,X)] += 1
                    feed += mm*abs(X-x)*(Y-y)*d["cell"]**2/1e6
                else:
                    self.assertEqual(mm, 0)
        expected = np.ones_like(count)
        for a,b,c,h in d["openings"]:
            expected[b:h, a:c] = 0
        np.testing.assert_array_equal(expected, count)
        np.testing.assert_array_equal(expected, np.isfinite(decode(d["final"], *count.shape)))
        b = d["balance"]
        self.assertAlmostEqual(feed, b["feed"])
        self.assertAlmostEqual(feed, b["retained"]+b["removed"]+b["lost"])

    def test_moves_only_in_park(self):
        d = self.d
        times = {f[0]: f[7:10] for f in d["frames"]}
        self.assertLessEqual(d["jointLoad"], 100)
        self.assertEqual(len(d["stops"])-1, sum(e[-1]=="move" for e in d["events"]))
        for s in d["stops"][1:]:
            self.assertEqual(d["events"][s["first"]][-1], "move")
            np.testing.assert_allclose(times[s["start"]], wall.PARK)
            np.testing.assert_allclose(times[s["ready"]], wall.PARK)
        for f in d["events"]:
            self.assertIn(f[0], times)

    def test_joint_compensation(self):
        baseline = wall.whole(seams=False)
        self.assertLess(self.d["seam"], baseline["seam"])
        self.assertGreater(self.d["within"], baseline["within"])
        self.assertGreater(self.d["balance"]["feed"], baseline["balance"]["feed"])

    def test_routes(self):
        with TestClient(create_app("localhost", with_robot=False, sim="wall")) as client:
            self.assertIn("Вся стена", client.get("/rawshan/plaster/whole.html").text)
            api = "/rawshan/api/plaster-sim/"
            for path in ("whole?layout=garage", "whole?mix=none", "cycle?rest=-10", "cycle?mix=water"):
                self.assertEqual(client.get(api+path).status_code, 422)
            data = client.get(api+"whole?layout=blank&rule=false").json()
            self.assertEqual(len(data["stops"]), 20)
            self.assertEqual(data["balance"]["removed"], 0.)
            self.assertEqual(data["openings"], [])
