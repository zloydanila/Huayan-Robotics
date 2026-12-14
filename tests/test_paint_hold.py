"""How the spray planner holds the gun (spray_path._fit_patch with collide.Fit), no robot: the camera hangs
~7 cm off the flange's axis and the gun is on the flange as configured by default (gun_tcp 0/0/200, no turn).
On a box's side walls the planned gun was horizontal with the fan vertical -- the camera's long body hanging
down into the table at the bottom stripe (the simulation, 2026-12-05: -111 mm). With the flange's body
given, the planner flips / leans / turns the strokes per patch so that the body check passes (~10 s)."""
import unittest

import numpy as np

from rawshan.calib.collect import pose_to_T
from rawshan.processes.paint import collide as CL
from rawshan.processes.paint import run as R
from rawshan.processes.paint import spray_path as SP

TABLE = dict(n=[0.0, 0.0, 1.0], d=0.0, center=[550.0, 0.0, 0.0])
STORE = dict(gun_tcp=[0.0, 0.0, 200.0, 0.0, 0.0, 0.0])          # the default: nozzle 20 cm out, no turn
X_DEPTH = np.eye(4)                                              # the camera ~ as on the robot (hand_eye.json)
X_DEPTH[:3, 3] = [-16.0, -71.0, 46.0]
START = [550.0, 0.0, 600.0, 180.0, 0.0, 0.0]


def _box(n=60000, size=(260.0, 180.0, 110.0), at=(550.0, 0.0), seed=0):
    """A box's top and four sides (no bottom: it lies on the table)."""
    rng = np.random.default_rng(seed)
    sx, sy, sz = size
    area = np.array([sx * sy, sy * sz, sy * sz, sx * sz, sx * sz])
    f = rng.choice(5, size=n, p=area / area.sum())
    P = np.c_[rng.uniform(-sx / 2, sx / 2, n), rng.uniform(-sy / 2, sy / 2, n), rng.uniform(0, sz, n)]
    P[f == 0, 2] = sz
    P[f == 1, 0], P[f == 2, 0] = sx / 2, -sx / 2
    P[f == 3, 1], P[f == 4, 1] = sy / 2, -sy / 2
    return P + [at[0], at[1], 0.0]


def _check(plan, store=STORE):
    X = pose_to_T(store["gun_tcp"])
    cmds, _ = R.build(plan, X, START, air=True)
    chk = CL.Checker(CL.flange_segments(store, X_DEPTH), plan.points, TABLE)
    return chk.check_route(START, [c["to"] for c in cmds])


class Margins(unittest.TestCase):
    def test_gun_down_high_is_clear_low_is_not(self):
        fit = CL.planner_fit(STORE, X_DEPTH, TABLE)
        down = SP.Waypoint(np.array([550.0, 0.0, 300.0]), np.array([0.0, 0.0, -1.0]), np.array([1.0, 0.0, 0.0]),
                           False, 0, 0, 0)
        low = SP.Waypoint(np.array([550.0, 0.0, 60.0]), np.array([1.0, 0.0, 0.0]), np.array([0.0, 0.0, 1.0]),
                          False, 0, 0, 0)
        m = fit.margins(np.array([down.T(), low.T()]))
        self.assertGreater(m[0], 0)
        self.assertLess(m[1], 0)                 # horizontal at 6 cm: the flange and the camera are in the table


    def test_camera_sweeps_into_part_between_clear_poses(self):
        import open3d as o3d
        camera = dict(name="камера", a=[0., 130., 0.], b=[0., 130., 0.], r=20.)
        fit = CL.Fit([camera], np.eye(4), TABLE)
        P = np.array([[550., -130., 100.]])
        fit.set_part(P)
        tree = o3d.geometry.KDTreeFlann(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P)))
        ends = [SP.Waypoint(np.array([x, 0., 100.]), np.array([0., 0., -1.]), np.array([1., 0., 0.]),
                            False, 250., k, -1) for k, x in enumerate((300., 800.))]
        a, b = ends
        self.assertTrue(np.all(fit.margins([a.T(), b.T()]) > 0))
        self.assertTrue(SP._segment_clear(a.pos, b.pos, tree, 90.))
        self.assertFalse(fit.transit_clear(a.T(), b.T(), 90.))
        route = SP._order_patches(ends, P, SP.SpraySettings(), TABLE, tree, fit)
        self.assertEqual([w.stripe for w in route], [-1, -2, -2, -1])
        self.assertTrue(all(not w.spray for w in route))
        self.assertTrue(all(fit.transit_clear(x.T(), y.T(), 90.) for x, y in zip(route, route[1:])))


class BoxSides(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.P = _box()
        cls.s = SP.SpraySettings()
        cls.plain = SP.plan_spray(cls.P, cls.s, table=TABLE)
        cls.plan = SP.plan_spray(cls.P, cls.s, table=TABLE, fit=CL.planner_fit(STORE, X_DEPTH, TABLE))

    def test_without_the_body_the_check_is_red(self):
        r = _check(self.plain)
        self.assertFalse(r["ok"])
        self.assertLess(r["min_table_mm"], CL.TABLE_GAP_MM)

    def test_with_the_body_the_check_passes(self):
        r = _check(self.plan)
        self.assertTrue(r["ok"], r["issues"][:3])
        self.assertGreaterEqual(r["min_table_mm"], CL.TABLE_GAP_MM)
        self.assertEqual(self.plan.warnings["body_blocked"], 0)

    def test_the_top_is_painted_as_planned_and_the_sides_are_held_otherwise(self):
        held = {}
        for p in self.plan.patches:
            if p.stripes:
                held["top" if p.normal[2] > 0.7 else "side"] = held.get("top" if p.normal[2] > 0.7 else "side", []) + [p]
        self.assertEqual([p.hold for p in held["top"]], ["полосы вдоль"])
        self.assertEqual(len(held["side"]), 4)
        self.assertGreater(self.plan.warnings["tilted_for_body"] + self.plan.warnings["turned_for_body"], 0)

    def test_the_fan_stays_across_the_stroke(self):
        for a, b in zip(self.plan.waypoints, self.plan.waypoints[1:]):
            if b.spray and b.stripe >= 0 and a.stripe == b.stripe:
                d = (b.aim - a.aim) / max(np.linalg.norm(b.aim - a.aim), 1e-9)
                self.assertLess(abs(float(d @ b.fan)), 0.2)

    def test_the_film_stays_even(self):
        keep = self.plan.paintable & (self.plan.points[:, 2] > 20.0)
        P, N = self.plan.points[keep], self.plan.normals[keep]
        r0 = SP.simulate_film(self.plain, P, N) / self.s.wet_film_um()
        r1 = SP.simulate_film(self.plan, P, N) / self.s.wet_film_um()
        ok0, ok1 = ((r0 > 0.7) & (r0 < 1.4)).mean(), ((r1 > 0.7) & (r1 < 1.4)).mean()
        self.assertGreater(ok1, 0.9, np.percentile(r1, [1, 5, 50, 95, 99]))
        self.assertGreater(ok1, ok0 - 0.05)
        self.assertEqual(self.plan.warnings["over_incidence"], 0)


class LiftOff(unittest.TestCase):
    def test_lift_after_a_far_side_wall_turns_the_gun_down_nearer_the_base(self):
        from types import SimpleNamespace
        X = pose_to_T(STORE["gun_tcp"])
        far = [SP.Waypoint(np.array([960.0, y, 60.0]), np.array([-1.0, 0.0, 0.0]), np.array([0.0, 0.0, 1.0]),
                           y > -100, 250.0, 0, 0) for y in (-100.0, 0.0, 100.0)]
        cmds, _ = R.build(SimpleNamespace(waypoints=far), X, START, air=True)
        last = cmds[-1]["to"]
        self.assertLess(np.linalg.norm(last[:3]), 1200.0)                  # as it was: flange at x 1340
        self.assertGreaterEqual(last[2], 60.0 + R.SAFE_ABOVE_MM - 0.01)    # the gun's nozzle at the safe height
        self.assertTrue(np.allclose(pose_to_T(last)[:3, 2], [0, 0, -1], atol=1e-3))   # gun straight down


class TurnedMount(unittest.TestCase):
    def test_a_gun_turned_on_the_flange_passes_too(self):
        store = dict(gun_tcp=[0.0, 0.0, 200.0, 0.0, 0.0, -90.0])
        X = pose_to_T(store["gun_tcp"])
        plan = SP.plan_spray(_box(seed=1), SP.SpraySettings(), table=TABLE,
                             fit=CL.Fit(CL.flange_segments(store, X_DEPTH), X, TABLE))
        r = _check(plan, store)
        self.assertTrue(r["ok"], r["issues"][:3])


if __name__ == "__main__":
    unittest.main()
