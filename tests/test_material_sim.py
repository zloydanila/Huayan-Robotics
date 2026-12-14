"""Geometry and material regression tests with synthetic samples only."""
import base64
import unittest
from unittest.mock import patch

import numpy as np
from fastapi.testclient import TestClient

from apps.web.server import create_app
from experiments.paint import arm_clearance, orientation as opt, playback
from experiments.sim import plaster_preview as wall
from rawshan.processes.paint import spray_path as sp


class ArmModel(unittest.TestCase):
    def setUp(self):
        world = playback.SCENES["box"]()
        self.scene = opt._truth(world)[0]
        self.fit = playback.collide.planner_fit(playback.DEFAULT_STORE, playback.SIM_T_FLANGE_DEPTH, world.table)
        self.pose = [0, 0, 860, 700, 0, 860, 700, 0, 692, 1, 0, 0]

    def test_mid_route_link_contact(self):
        for obstacle, elbow in [("part", [500, 0, 110]), ("table", [0, 300, 120])]:
            with self.subTest(obstacle=obstacle):
                poses = [self.pose, elbow+self.pose[3:], self.pose]
                result = arm_clearance.check(poses, self.scene, np.zeros(3), self.fit)
                self.assertFalse(result["ok"])
                self.assertFalse(result["gaps"][obstacle]["ok"])
                self.assertEqual(result["gaps"][obstacle]["frame"], 1)

    def test_base_and_missing_samples(self):
        near = self.pose[:3]+[0, 0, 210, 0, 0, 378, 1, 0, 0]
        result = arm_clearance.check([near], self.scene, np.zeros(3), self.fit)
        self.assertFalse(result["gaps"]["base"]["ok"])
        self.assertFalse(arm_clearance.check([self.pose], self.scene, [-550,0,0], self.fit)["gaps"]["part"]["ok"])
        with self.assertRaises(ValueError):
            arm_clearance.check([], self.scene, np.zeros(3), self.fit)

    def test_dwell_cap_and_dry_moves(self):
        def wp(x, wet):
            return sp.Waypoint(np.array([x, 0., 180.]), np.array([0., 0., -1.]),
                               np.array([0., 1., 0.]), wet, 200., 0, 0)
        points = np.array([[0., 0., 0.], [50., 0., 0.]])
        plan = sp.SprayPlan(sp.SpraySettings(), [wp(0,False),wp(10,True),wp(40,False),wp(50,True)],
                            [], points, np.tile([0.,0.,1.], (2,1)))
        film = np.eye(2)*plan.settings.wet_film_um()*1.5
        with patch.object(sp, "simulate_film", side_effect=list(film)):
            self.assertTrue(opt.level_film(plan,{1:1.}))
        self.assertEqual([w.speed for w in plan.waypoints[:3]], [200.]*3)
        self.assertGreater(plan.waypoints[3].speed, 200.)
        self.assertLessEqual(plan.waypoints[3].speed, 200./.82)


class PlasterPreview(unittest.TestCase):
    def test_known_wall_and_volume(self):
        for width, opening, constant in [(40,False,False),(60,True,False),(100,True,True)]:
            data = wall.preview(width=width, opening=opening, constant=constant)
            self.assertLess(data["error"], .02)
            target = np.frombuffer(base64.b64decode(data["target"]), "<i2").reshape(data["ny"],data["nx"])
            valid = target != -32768
            self.assertEqual(bool((~valid).any()), opening)
            layer = np.zeros_like(target, dtype=float)
            at = dry = 0
            for end,x0,y0,x1,y1,amount,k in data["events"]:
                self.assertGreater(end, at)
                at = end
                if amount:
                    layer[y0:y1,min(x0,x1):max(x0,x1)] += amount
                else:
                    dry += 1
            self.assertGreater(dry,0)
            self.assertAlmostEqual(layer[valid].sum()*data["cell"]**2/1e6,data["deposited"],delta=.0001)
            self.assertAlmostEqual(data["planned"]-data["deposited"],data["missing"]-data["excess"],delta=.00021)

    def test_pump_and_api(self):
        with TestClient(create_app("localhost", with_robot=False,sim="wall")) as client:
            self.assertIn("Параметры слоя",client.get("/rawshan/plaster/").text)
            self.assertEqual(client.get("/rawshan/api/plaster-sim?width=1").status_code,422)
            variable=client.get("/rawshan/api/plaster-sim").json()
            constant=client.get("/rawshan/api/plaster-sim?constant=true").json()
            self.assertEqual(variable["target"],constant["target"])
            self.assertGreater(constant["excess"],variable["excess"])
        real=create_app("localhost",with_robot=False)
        self.assertFalse(any(r.path in ("/rawshan/api/plaster-sim","/rawshan/plaster") for r in real.routes))
