"""Offline paint search. No station or hardware connection."""
import unittest
from unittest.mock import patch

import numpy as np

from experiments.paint import orientation as opt
from rawshan.hw.arm import elfin_kinematics as kin
from rawshan.processes.paint import collide, spray_path as sp
from rawshan.processes.paint.process import DEFAULT_STORE
from rawshan.scan.object.sim import SIM_T_FLANGE_DEPTH, SimWorld


class PoseSearch(unittest.TestCase):
    def test_fast_branch_matches_forward_model_and_reports_overreach(self):
        joints = np.array([[20, -20, 80, 30, 65, 125], [60, 10, 110, -145, 40, -112],
                           [0, 20, 90, 120, 110, -35]])
        flange = np.array([kin.fk_T(q) for q in joints])
        q, distance, radius = opt.branch(flange)
        np.testing.assert_allclose(q, joints, atol=1e-6)
        self.assertTrue(np.all(distance < kin.A2 + kin.D4))
        self.assertTrue(np.all(radius > 0))
        flange[:, 0, 3] += 3000.
        self.assertTrue(np.all(opt.branch(flange)[1] > kin.A2 + kin.D4))

    def setUp(self):
        self.world = SimWorld.box_on_table()
        self.fit = collide.planner_fit(DEFAULT_STORE, SIM_T_FLANGE_DEPTH, self.world.table)

    def test_all_aims_preserved_and_original_scan_unchanged(self):
        x, y = np.mgrid[390.:710.:3., -90.:90.:3.]
        surface = np.c_[x.ravel(), y.ravel(), np.full(x.size, 120.)]
        plan = sp.plan_spray(surface, sp.SpraySettings(balance_iters=0), table=self.world.table, fit=self.fit)
        before = plan.to_json()
        points = plan.points.copy()
        choices = [opt.candidates(plan, i, self.fit) for i, p in enumerate(plan.patches) if p.stripes]
        self.assertTrue(choices)
        trials = opt.placements(choices, relocate=False)
        self.assertEqual(len(trials), 1)
        self.assertEqual(trials[0][1], (550, 0))
        trial = (0., (470, 380), trials[0][2])
        result = opt.assemble(plan, choices, trial, self.fit)
        self.assertEqual(plan.to_json(), before)
        np.testing.assert_array_equal(plan.points, points)
        a = [w for w in plan.waypoints if w.stripe >= 0]
        b = [w for w in result.waypoints if w.stripe >= 0]
        self.assertEqual([(w.stripe, w.spray) for w in a], [(w.stripe, w.spray) for w in b])
        for old, new in zip(a, b):
            np.testing.assert_allclose(new.pos + new.axis * plan.settings.standoff_mm, old.aim + [-80, 380, 0])
            self.assertLessEqual(new.incidence_deg, plan.settings.max_incidence_deg)
        self.assertTrue(all(not w.spray for w in result.waypoints if w.stripe < 0))
        wet = [w.speed for w in result.waypoints if w.spray]
        opt._idle_speeds(result, self.fit)
        self.assertEqual([w.speed for w in result.waypoints if w.spray], wet)

    def test_local_fit_adjusts_only_wet_segments_and_limits_changes(self):
        def wp(x, wet):
            return sp.Waypoint(np.array([x, 0., 300.]), np.array([0., 0., -1.]),
                               np.array([0., 1., 0.]), wet, 200., 0, 0)
        plan = sp.SprayPlan(sp.SpraySettings(), [wp(0., False), wp(20., True), wp(40., False), wp(60., True)],
                            [], np.zeros((2, 3)), np.array([[0., 0., 1.]] * 2))
        target = plan.settings.wet_film_um()
        with patch.object(sp, "simulate_film", side_effect=[np.array([.5, 0.])*target, np.array([0., 1.6])*target]):
            opt._balance_local(plan)
        speeds = [w.speed for w in plan.waypoints]
        self.assertEqual(speeds[::2], [200., 200.])
        self.assertLess(speeds[1], 200.)
        self.assertGreater(speeds[3], 200.)
        self.assertGreaterEqual(min(speeds), 200./1.22)
        self.assertLessEqual(max(speeds), 200./.82)

    def test_unreachable_pose_is_not_accepted_by_the_exact_check(self):
        from experiments.paint.audit_scan import check_plan
        points = np.array([[550., 0., 120.]])
        waypoints = [sp.Waypoint(np.array([x, 0., 400.]), np.array([0., 0., -1.]),
                                 np.array([0., 1., 0.]), False, 100., 0, 0) for x in (1600., 1700.)]
        plan = sp.SprayPlan(sp.SpraySettings(), waypoints, [], points, np.array([[0., 0., 1.]]))
        check = check_plan(plan, self.world, step_mm=5.)
        self.assertTrue(check["body"]["ok"])
        self.assertEqual(check["ik"]["worst"], "bad")

    def test_reference_check_catches_a_crossing_through_the_box(self):
        from types import SimpleNamespace
        scene = opt._truth(self.world)[0]
        plan = SimpleNamespace(settings=sp.SpraySettings())
        # Downward gun with 200 mm offset. Tip goes through the box between endpoints.
        commands = [dict(to=[x, 0., 280., 180., 0., 0.]) for x in (100., 1000.)]
        with patch("rawshan.processes.paint.run.build", return_value=(commands, [])):
            geometry = opt._verify_geometry(plan, self.fit, scene, np.zeros(3))
        self.assertFalse(geometry["ok"])
        self.assertLess(geometry["tip_mm"], 0)
