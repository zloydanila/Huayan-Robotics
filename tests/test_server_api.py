"""Web server without the robot: command whitelist, argument filtering, path safety (~5 s)."""
import os
import sys
import tempfile
import unittest
from unittest.mock import patch

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

from apps.web import server  # noqa: E402


class ServerApi(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import warnings
        warnings.filterwarnings("ignore", category=DeprecationWarning)
        from fastapi.testclient import TestClient
        app = server.create_app("127.0.0.1", with_robot=False)
        app.state.service = None          # what the lifespan sets without a robot (lifespan isn't run: no ports opened)
        cls.c = TestClient(app)

    def test_station_rolling_archive(self):
        import io
        import json
        import zipfile
        from types import SimpleNamespace
        from rawshan.station.journal import Journal
        self.assertEqual(self.c.get("/rawshan/api/trace.zip").status_code, 503)
        history = Journal(2)
        history.add("frame")
        history.command("jog", {"mm": 5, "file": "not exported"})
        history.add("message", text="Тест")
        with patch.object(self.c.app.state, "service", SimpleNamespace(journal=history)):
            result = self.c.get("/rawshan/api/trace.zip")
        self.assertEqual(result.status_code, 200)
        with zipfile.ZipFile(io.BytesIO(result.content)) as archive:
            self.assertEqual(json.loads(archive.read("summary.json"))["skipped"], 1)
            events = list(map(json.loads, archive.read("events.jsonl").splitlines()))
            self.assertEqual(events[0]["params"], {"mm": 5})
            self.assertEqual(events[1]["text"], "Тест")

    def test_unknown_command_is_rejected(self):
        self.assertEqual(self.c.post("/rawshan/api/cmd/shutdown_everything").status_code, 404)

    def test_known_command_without_robot(self):
        self.assertEqual(self.c.post("/rawshan/api/cmd/stop").status_code, 503)

    def test_new_commands_are_whitelisted(self):
        for name in ("jog", "jog_stop", "auto_calibrate", "shift_area"):
            self.assertIn(name, server.ALLOWED_COMMANDS)
        self.assertEqual(server.COMMAND_ARGS["shift_area"], {"dx", "dy"})

    def test_quicklink_commands_are_whitelisted(self):
        for name in ("ql_lock", "ql_unlock"):
            self.assertIn(name, server.ALLOWED_COMMANDS)
            self.assertNotIn(name, server.COMMAND_ARGS)   # no arguments

    def test_fill_rejects_bad_run_names(self):
        for bad in ("..%2F..%2Fsecret", "20261118_082106/../x", "abc"):
            self.assertEqual(self.c.get(f"/rawshan/api/fill?run={bad}&layer=5").status_code, 404, bad)

    def test_fill_rejects_odd_layer(self):
        # Validation needs a run directory, but should reject 7 mm before reading any scan.
        from apps.web.routes import plaster
        run = "20261214_120000"
        with tempfile.TemporaryDirectory() as root, patch.object(plaster, "RUNS_DIR", root):
            os.mkdir(os.path.join(root, run))
            self.assertEqual(self.c.get(f"/rawshan/api/fill?run={run}&layer=7").status_code, 400)

    def test_wall_ids_are_checked(self):
        self.assertEqual(self.c.get("/rawshan/api/walls/..%5C..%5Cx").status_code, 400)
        self.assertEqual(self.c.post("/rawshan/api/walls/nope/add", json={"run": "../../x"}).status_code, 400)

    def test_report_rejects_bad_requests(self):
        self.assertEqual(self.c.get("/rawshan/api/report").status_code, 400)
        self.assertEqual(self.c.get("/rawshan/api/report?run=..%2F..%2Fx").status_code, 404)
        self.assertEqual(self.c.get("/rawshan/api/report?wall=..%5C..%5Cx").status_code, 400)

    def test_state_without_robot(self):
        self.assertEqual(self.c.get("/rawshan/api/state").json()["status"], "no-robot")


    def test_trajectory_rejects_bad_input(self):
        self.assertEqual(self.c.get("/rawshan/api/trajectory?run=../x&layer=5").status_code, 404)
        self.assertEqual(self.c.get("/rawshan/api/trajectory?run=20261118_100112&layer=5&width=55").status_code, 400)


    def test_traj_dry_passes_a_run_name_but_no_path(self):
        got = []

        class Svc:
            def heartbeat(self):
                pass

            def command(self, name, **kw):
                got.append((name, kw))
        self.c.app.state.service = Svc()
        try:
            self.c.post("/rawshan/api/cmd/traj_dry", json={"run": "20261126_064850", "layer": 5, "width": 60, "pass_mm": 10})
            self.c.post("/rawshan/api/cmd/traj_dry", json={"run": "../../etc", "layer": 5})
        finally:
            self.c.app.state.service = None
        self.assertEqual(got[0], ("traj_dry", {"run": "20261126_064850", "layer": 5, "width": 60, "pass_mm": 10}))
        self.assertNotIn("run", got[1][1])


    def test_mapview_rejects_bad_input(self):
        self.assertEqual(self.c.get("/rawshan/api/mapview?run=../x").status_code, 404)
        self.assertIn("point_at", server.ALLOWED_COMMANDS)
        self.assertEqual(server.COMMAND_ARGS["point_at"], {"run", "u", "v"})


if __name__ == "__main__":
    unittest.main()
