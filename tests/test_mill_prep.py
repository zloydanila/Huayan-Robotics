"""Operator workflows on port 8100. No hardware and no shared program or calibration writes."""
import hashlib
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from fastapi.testclient import TestClient

import fakes
from apps.mill.server import create_app
from apps.mill.service import MillService
from rawshan.core import paths
from rawshan.processes.milling import programs as P, stock, surface_camera
from test_milling_optimize import A4, file_for


def digest(text):
    return hashlib.sha256(text.encode()).hexdigest()


class Panel(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.enterContext(patch.object(paths, "MILLING_DIR", tmp.name))
        self.service = MillService(store_file=str(Path(tmp.name) / "settings.json"))
        self.addCleanup(self.service.shutdown)
        # Keep the fake camera in this process even when tests run on Windows.
        from apps.mill import stock_worker
        self.service.stock._observe = stock_worker.observe
        self.app = create_app(self.service, pendant=False)
        self.client = self.enterContext(TestClient(self.app))
        self.wait(lambda s: s.get("status") == "disconnected")

    def wait(self, cond):
        start = time.monotonic()
        while time.monotonic()-start < 5:
            state = self.service.snapshot()
            if cond(state):
                return state
            time.sleep(.02)
        self.fail(f"Нет результата. Сообщения {state.get('messages')}")

    def test_comparison_then_exclusive_save(self):
        source = file_for(0, 60, 10, 70)
        name = P.save("job.nc", source)
        P.save("job_opt.nc", "unrelated")
        req = dict(name=name, digest=digest(source))
        def post(**extra):
            return self.client.post("/mill/api/optimize", json=dict(req, **extra))
        out = post().json()
        self.assertTrue(out["metrics"]["changed"],out)
        self.assertEqual(len(out["before"]), 3)
        self.assertEqual(len(out["after"]), 3)
        self.assertEqual(len(P.listing()), 2)
        for args in [dict(candidate="bad",confirmed=True),
                     dict(candidate=out["candidate"],confirmed=1),
                     dict(candidate=out["candidate"]),dict(text=source)]:
            self.assertEqual(post(**args).status_code,400)
        args = dict(candidate=out["candidate"],confirmed=True)
        copy = post(**args).json()
        self.assertEqual(copy["name"],"job_opt_2.nc")
        self.assertEqual(digest(P.load_text(copy["name"])), out["candidate"])
        self.assertEqual(P.load_text("job_opt.nc"), "unrelated")
        self.assertEqual(P.load_text(name),source)
        self.assertFalse(self.service.machine.program)
        P.save(name,source+"\n")
        self.assertEqual(post(**args).status_code,400)
        self.assertEqual(len(P.listing()), 3)

    def test_offline_preparation_has_no_controller_commands_or_proxy(self):
        with TestClient(create_app(self.service, offline=True)) as c:
            self.assertTrue(c.get("/mill/api/state").json()["offline"])
            for name in ("connect","stock_capture","jog","surface_start","run"):
                self.assertEqual(c.post("/mill/api/cmd/"+name,json={}).status_code,403)
            self.assertEqual(c.get("/ui/").status_code,404)
            self.assertEqual(c.get("/").url.path,"/mill/")
            result = c.get("/mill/api/demo/stock").json()
            self.assertTrue(result["example"])
            self.assertAlmostEqual(result["result"]["width_mm"],297,delta=1)
            example = c.get("/mill/api/demo/surface").json()
            self.assertEqual(example["before"]["scan"]["quality"]["state"],"rescan")
            self.assertEqual(example["after"]["scan"]["quality"]["coverage"],100)
            self.assertTrue(example["after"]["scan"]["verification"]["passed"])
            a4 = c.get("/mill/api/demo/surface?a4=true").json()
            self.assertTrue(a4["before"]["scan"]["quality"]["can_rescan"])
            self.assertEqual(a4["after"]["views"], a4["before"]["views"] + 1)
            self.assertTrue(a4["after"]["scan"]["verification"]["passed"])
            self.assertIsNone(self.service.machine.survey)
            self.assertFalse(self.service.stock.status)

    def test_gerb_reordered_travel_keeps_cut_mask_and_z_checks(self):
        from apps.mill.prep_demo import surface_example
        from rawshan.processes.milling import gcode, optimize

        source = A4.read_text(encoding="utf-8")
        copy, metrics = optimize.optimize(source)
        self.assertTrue(metrics["changed"])
        original = surface_example(gcode.parse(source))
        reordered = surface_example(gcode.parse(copy))
        self.assertEqual(original["band"], reordered["band"])
        for stage in ("before", "after"):
            self.assertEqual(original[stage]["scan"]["quality"], reordered[stage]["scan"]["quality"])
        result = reordered["after"]["scan"]
        self.assertEqual(result["control"], 5)
        self.assertEqual(len(result["verification"]["points"]), 3)
        self.assertTrue(result["verification"]["passed"])
        self.assertEqual(original["after"]["scan"]["verification"], result["verification"])

    def test_new_commands_are_strict(self):
        cmd = "/mill/api/cmd/"
        for name, body in (("stock_capture",dict(owner=3)),("surface_rescan",dict(rev=1)),
                           ("surface_verify",dict(rev=1,clearance=20,count=4)),
                           ("surface_verify",dict(rev=1,clearance=20,count=True)),
                           ("surface_rescan",dict(rev=1,clearance=0))):
            self.assertEqual(self.client.post(cmd+name,json=body).status_code,400)
        with patch.object(self.service,"command",return_value=True) as mock:
            data = dict(rev=1,clearance=20,count=3)
            self.assertEqual(self.client.post(cmd+"surface_verify",json=data).status_code,200)
            mock.assert_called_once_with("surface_verify",**data)

    def test_ucs_requires_explicit_turn_and_forwards_it(self):
        with patch.object(self.service, "command", return_value=True) as command:
            for name in ("surface_setup", "surface_setup_start"):
                url = "/mill/api/cmd/"+name
                args = dict(kind="table", size=0, clearance=20, rev=3)
                if name.endswith("_start"):
                    args["owner"] = 4
                self.assertEqual(self.client.post(url, json=args).status_code, 400)
                for turn in (True, 180., 45, -90, "0"):
                    self.assertEqual(self.client.post(url, json=dict(args, turn=turn)).status_code, 400)
                args["turn"] = 180
                self.assertEqual(self.client.post(url, json=args).status_code, 200)
                command.assert_called_with(name, **args)

    def test_grid_wait_has_only_two_allowed_heights(self):
        with patch.object(self.service, "command", return_value=True) as command:
            for name in ("surface_setup", "surface_setup_start"):
                url = "/mill/api/cmd/"+name
                args = dict(kind="level", size=5, clearance=20, turn=180, rev=1)
                if name.endswith("_start"):
                    args["owner"] = 4
                for wait in (8, 10, 9.0, True, "9"):
                    self.assertEqual(self.client.post(url, json=dict(args, grid_wait=wait)).status_code, 400)
                for wait in (9, 12):
                    data = dict(args, grid_wait=wait)
                    self.assertEqual(self.client.post(url, json=data).status_code, 200)
                    command.assert_called_with(name, **data)

    def test_fit_and_independent_checks_have_distinct_commands(self):
        uri = "/mill/api/cmd/surface_"
        with patch.object(self.service, "command", return_value=True) as command:
            for action, counts in [("adaptive", (1, 2, 5, 7)), ("verify", (1, 2, 3))]:
                for n in (1, 2, 3, 5, 7, 7.0, False):
                    with self.subTest(action=action, count=n):
                        command.reset_mock()
                        body = dict(rev=1, clearance=25, count=n)
                        r = self.client.post(uri + action, json=body)
                        if type(n) is int and n in counts:
                            self.assertEqual(r.status_code, 200)
                            command.assert_called_once_with("surface_" + action, **body)
                        else:
                            self.assertEqual(r.status_code, 400)
                            command.assert_not_called()
            for action in ("adaptive", "verify", "rescan", "discard"):
                body = dict(rev=1.5)
                if action != "discard":
                    body["clearance"] = 20
                if action in ("adaptive", "verify"):
                    body["count"] = 2
                self.assertEqual(self.client.post(uri + action, json=body).status_code, 400)

    def test_unresponsive_sdk_does_not_block_panel_or_stop(self):
        import subprocess
        import sys
        from apps.mill import stock_worker
        spawn = subprocess.Popen
        children = []

        def stall(command, **kwargs):
            proc = spawn([sys.executable, "-c", "import time; time.sleep(60)"], **kwargs)
            children.append(proc)
            return proc

        self.service.stock._observe = stock_worker.isolated
        with patch.object(stock_worker.subprocess, "Popen", side_effect=stall), \
                patch.object(stock_worker, "CAPTURE_TIMEOUT", 1.5):
            for stop in (True, False):
                self.assertEqual(self.client.post("/mill/api/cmd/stock_capture", json={}).status_code, 200)
                self.wait(lambda s: s["stock"].get("busy") and children)
                self.assertTrue(self.client.get("/mill/api/state").json()["stock"]["busy"])
                self.assertEqual(self.client.post("/mill/api/heartbeat", json={}).status_code, 200)
                if stop:
                    self.assertEqual(self.client.post("/mill/api/cmd/stop", json={}).status_code, 200)
                result = self.wait(lambda s: not s["stock"]["busy"])["stock"]
                self.assertIn("отменена" if stop else "SDK не ответил", result["error"])
                self.assertFalse(result["image"])
                self.service.machine._capture_thread.join(2)
                self.assertIsNotNone(children.pop().poll())
                self.assertIsNone(self.service.machine.arm)

    def test_stock_without_arm_and_rejected_image_replaces_result(self):
        shot = stock.demo_shot()
        m = self.service.machine
        with patch.object(surface_camera,"capture",return_value=shot) as cap:
            self.assertEqual(self.client.post("/mill/api/cmd/stock_capture",json={}).status_code,200)
            good = self.wait(lambda s:s["stock"].get("result"))["stock"]
            self.assertTrue(cap.call_args.kwargs["raw"])
            self.assertNotIn("base",good)
            url = f"/mill/api/stock/{good['rev']}.jpg"
            self.assertEqual(self.client.get(url).content,shot.jpeg)
            shot.blocked = "Нет устойчивой глубины"
            self.service.command("stock_capture")
            bad = self.wait(lambda s:s["stock"].get("error"))["stock"]
            self.assertNotIn("result",bad)
            self.assertEqual(self.client.get(url).status_code,404)
            self.assertEqual(self.client.get(f"/mill/api/stock/{bad['rev']}.jpg").content,shot.jpeg)
            self.assertIsNone(m.ucs)
            self.assertIsNone(m.arm)
            self.assertIsNone(m.survey)

    def test_camera_is_stationary_and_stop_invalidates_late_result(self):
        arm, shot = fakes.FakeArm(), stock.demo_shot()
        release = threading.Event()
        self.addCleanup(release.set)
        def wait_capture(*a, **kw):
            release.wait(4)
            return shot
        with patch("apps.mill.service.ElfinArm",return_value=arm), patch.object(surface_camera,"capture",side_effect=wait_capture):
            self.service.command("connect")
            self.wait(lambda s:s["status"]=="ready")
            for stop in (False,True):
                self.service.command("stock_capture")
                self.wait(lambda s:s["stock"].get("busy"))
                self.service.command("jog_step",dir="x+",frame=0,dist=2,speed=10)
                self.wait(lambda s:any("Дождитесь распознавания" in msg["text"] for msg in s["messages"]))
                self.assertFalse(arm.moves)
                if stop:
                    self.service.command("stop")
                else:
                    arm.p[0] += 1
                error = self.wait(lambda s:s["stock"].get("error"))["stock"]
                self.assertIn("отменена" if stop else "сместилась",error["error"])
                release.set()
                self.service.machine._capture_thread.join(2)
                self.assertEqual(error,self.service.stock.status)
                release.clear()

    def test_calibrated_camera_suggests_a_wall_but_does_not_change_ucs(self):
        import numpy as np
        arm, shot = fakes.FakeArm(), stock.demo_shot()
        arm.p[:] = [100., 200., 300., -90., 0., 0.]
        with patch("apps.mill.service.ElfinArm",return_value=arm), \
                patch.object(surface_camera,"capture",return_value=shot), \
                patch("rawshan.calib.to_base.calibration",return_value=(np.eye(4), np.eye(4))):
            self.service.command("connect")
            self.wait(lambda s:s["status"]=="ready")
            self.service.command("stock_capture")
            report = self.wait(lambda s:s["stock"].get("base"))["stock"]
            self.assertEqual(report["base"]["kind"], "wall")
            self.assertFalse(arm.moves)
            self.assertIsNone(self.service.machine.ucs)
