"""Simulation preview contracts. No service lifespan, controller or device access."""
import base64
import gzip
import json
import threading
import time
import unittest
from unittest.mock import patch

import numpy as np
from fastapi.testclient import TestClient

from apps.web.server import create_app
from experiments.paint.playback import DEFAULTS, SCENES

API = "/rawshan/api/paint-sim/"


class PaintPreview(unittest.TestCase):
    def setUp(self):
        self.client = TestClient(create_app("localhost", with_robot=False, sim="hood"))
        self.addCleanup(self.client.close)

    def test_only_mounted_in_simulation(self):
        real = create_app("localhost", with_robot=False)
        self.assertFalse(any("paint-sim" in r.path or r.path == "/rawshan/paint" for r in real.routes))
        self.assertIn("/rawshan/paint/?scene=hood", self.client.get("/ui/").text)
        self.assertIn("Карта покрытия", self.client.get("/rawshan/paint/").text)
        for path in ("paint/", "paint/studio.js", "plaster/", "plaster/wall.js"):
            self.assertEqual(self.client.get("/rawshan/"+path).headers["cache-control"], "no-cache")
        self.assertEqual(self.client.get("/unavailable").status_code, 404)
        self.assertEqual(self.client.get(API+"demo/unknown").status_code, 404)

    def test_geometry_and_film_agree_with_playback(self):
        for scene in SCENES:
            with self.subTest(scene=scene):
                response = self.client.get(API+"demo/"+scene)
                self.assertEqual(response.headers["content-encoding"], "gzip")
                data = response.json()
                self.assertEqual(data["name"], scene)
                self.assertEqual(data["settings"], DEFAULTS)
                n = len(data["vertices"])
                self.assertEqual(sum(h*w for h,w in data["grids"]), n)
                self.assertEqual(set(data["variants"]), {"original", "fixed", "best", "level"})
                for plan in data["variants"].values():
                    self.assertEqual(len(plan["film"]), n)
                    bands = plan["bands"]
                    self.assertEqual([b["width"] for b in bands], [5, 10, 20])
                    inside = [b["inside"] for b in bands] + [plan["coverage"]]
                    self.assertEqual(inside, sorted(inside))
                    for band in bands:
                        self.assertAlmostEqual(band["thin"] + band["inside"] + band["thick"], 100, delta=.02)
                    if plan["blocked"]:
                        for key in ("frames", "increments", "moves"):
                            self.assertNotIn(key, plan)
                best, level = data["variants"]["best"], data["variants"]["level"]
                self.assertEqual(best["path"], level["path"])
                self.assertEqual(best["centre"], level["centre"])
                self.assertGreater(level["bands"][1]["inside"], best["bands"][1]["inside"])
                for v in (best, level):
                    self.assertTrue(v["links"]["ok"])
                    self.assertEqual(v["links"]["samples"], len(v["frames"]))
                    for gap in v["links"]["gaps"].values():
                        self.assertGreaterEqual(gap["mm"], gap["limit"])
                        self.assertLess(gap["frame"], len(v["frames"]))
                    self.check_playback(v, n)

    def check_playback(self, v, n):
        self.assertFalse(v["blocked"])
        self.assertTrue(v["clearance"]["ok"] and v["body"]["ok"])
        self.assertGreater(v["coverage"], 95)
        f = np.array(v["frames"])
        self.assertTrue(np.all(np.diff(f[:,0]) > 0))
        self.assertEqual(f[0,0], 0)
        moves = np.array(v["moves"])
        self.assertTrue(np.all(np.diff(moves[:,0]) > 0))
        np.testing.assert_array_equal(f[np.searchsorted(f[:,0],moves[:,0]),0], moves[:,0])
        self.assertEqual(f[-1,0], moves[-1,0])
        elbow, wrist, flange, fan = np.split(f[:,1:], 4, axis=1)
        for vectors, size in [(elbow-[0,0,260],600), (wrist-elbow,700), (flange-wrist,168), (fan,1)]:
            np.testing.assert_allclose(np.linalg.norm(vectors,axis=1), size, atol=.0001)
        # The last command is a withdrawal. The N before it land on the N nozzle waypoints.
        ends = np.searchsorted(f[:,0], moves[-len(v["path"])-1:-1,0])
        tip = flange + (flange-wrist)*200/168
        np.testing.assert_allclose(tip[ends], np.array(v["path"])[:,:3], atol=.05)
        rows = moves[moves[:,1]>=0,1]
        np.testing.assert_array_equal(rows, np.arange(len(rows)))
        wet = np.frombuffer(base64.b64decode(v["increments"]), "<u2").reshape(len(rows), n)
        np.testing.assert_allclose(wet.sum(axis=0)*.01, v["film"], atol=.15)
    def test_jobs_validate_deduplicate_and_limit_concurrency(self):
        body = dict(DEFAULTS, scene="box", flow=160)
        for key, value in [("scene","step"), ("speed",True), ("flow",301), ("overlap",25.5)]:
            self.assertEqual(self.client.post(API+"jobs",json={**body,key:value}).status_code,422)
        gate = threading.Event()

        def compute(scene, settings, progress):
            progress("Проверка")
            gate.wait(5)
            return gzip.compress(json.dumps([scene,settings["flow"]]).encode())

        with patch("experiments.paint.playback.compute", compute):
            key = self.client.post(API+"jobs", json=body).json()["id"]
            try:
                self.assertEqual(self.client.post(API+"jobs", json=body).json()["id"], key)
                self.assertEqual(self.client.post(API+"jobs", json=dict(body, flow=150)).status_code, 409)
                self.assertEqual(self.client.get(API+"jobs/"+key).json()["state"], "running")
            finally:
                gate.set()
            for _ in range(50):
                result = self.client.get(API+"jobs/"+key, headers={"accept-encoding":"identity"}).json()
                if isinstance(result, list):
                    break
                time.sleep(.01)
            self.assertEqual(result, ["box",160])
            self.assertEqual(self.client.post(API+"jobs", json=body).json()["id"], key)
