"""Milling, G-code programs loaded from the panel: names, saving, listing, preview, and the web API
(/rawshan/api/milling/...; the API part runs where FastAPI is installed -- the robot computer's .venv)."""
import os
import tempfile
import unittest

from rawshan.core import paths
from rawshan.processes.milling import programs as P

SQUARE = "G21 G90\nG0 Z2\nG1 Z-1 F300\nG1 X20 F600\nY10\nX0\nY0\nG0 Z5\nM30\n"


class Programs(unittest.TestCase):
    def setUp(self):
        self._old = paths.MILLING_DIR
        paths.MILLING_DIR = tempfile.mkdtemp()      # never the robot's own data/

    def tearDown(self):
        paths.MILLING_DIR = self._old

    def test_names(self):
        for ok in ("square.nc", "Деталь 1 (черновая).gcode", "a-b_c.NGC"):
            self.assertEqual(P.clean_name(ok), ok)
        for bad in ("../x.nc", "a/b.nc", "a\\b.nc", "x.exe", "", "..", "x.nc/", 17):
            with self.assertRaises(P.ProgramError, msg=bad):
                P.clean_name(bad)

    def test_failed_replace_preserves_the_previous_program(self):
        from unittest.mock import patch
        P.save("one.nc", SQUARE)
        with patch.object(P.os, "replace", side_effect=OSError("disk full")):
            with self.assertRaises(OSError):
                P.save("one.nc", "G0 X20")
        self.assertEqual(P.load_text("one.nc"), SQUARE)
        self.assertEqual(os.listdir(P.folder()), ["one.nc"])

    def test_save_list_preview(self):
        P.save("one.nc", SQUARE)
        P.save("two.nc", "G1 X10\n")                 # no F: an error, still saved and listed
        names = [p["name"] for p in P.listing()]
        self.assertEqual(sorted(names), ["one.nc", "two.nc"])
        d = P.preview("one.nc")
        self.assertTrue(d["ok"])
        self.assertEqual(d["stats"]["cut_mm"], 3 + 2 * 20 + 2 * 10)
        self.assertEqual(d["cut_bounds"], [[0, 0, -1], [20, 10, 2]])
        d2 = P.preview("two.nc")
        self.assertFalse(d2["ok"])
        self.assertIn("без подачи F", d2["errors"][0][1])
        with self.assertRaises(P.ProgramError):
            P.preview("missing.nc")


try:
    import fastapi  # noqa: F401
    HAVE_FASTAPI = True
except ImportError:
    HAVE_FASTAPI = False


@unittest.skipUnless(HAVE_FASTAPI, "FastAPI is not installed here")
class MillingApi(unittest.TestCase):
    def setUp(self):
        import warnings
        warnings.filterwarnings("ignore", category=DeprecationWarning)
        from fastapi.testclient import TestClient
        from apps.web import server
        self._old = paths.MILLING_DIR
        paths.MILLING_DIR = tempfile.mkdtemp()
        app = server.create_app("127.0.0.1", with_robot=False)
        app.state.service = None
        self.c = TestClient(app)

    def tearDown(self):
        paths.MILLING_DIR = self._old

    def test_upload_list_open(self):
        r = self.c.post("/rawshan/api/milling/program", json={"name": "sq.nc", "text": SQUARE})
        self.assertEqual(r.status_code, 200, r.text)
        self.assertTrue(r.json()["ok"])
        self.assertEqual([p["name"] for p in self.c.get("/rawshan/api/milling/programs").json()], ["sq.nc"])
        r = self.c.get("/rawshan/api/milling/program", params={"name": "sq.nc"})
        self.assertEqual(r.status_code, 200)
        self.assertEqual(len(r.json()["paths"]), 7)

    def test_bad_names_and_bodies(self):
        self.assertEqual(self.c.post("/rawshan/api/milling/program", json={"name": "../x.nc", "text": "G0"}).status_code, 400)
        self.assertEqual(self.c.post("/rawshan/api/milling/program", json={"name": "x.nc"}).status_code, 400)
        self.assertEqual(self.c.get("/rawshan/api/milling/program", params={"name": "..%2Fx.nc"}).status_code, 404)
        self.assertEqual(self.c.get("/rawshan/api/milling/program", params={"name": "none.nc"}).status_code, 404)


if __name__ == "__main__":
    unittest.main()


@unittest.skipUnless(HAVE_FASTAPI, "FastAPI is not installed here")
class CommandArgs(unittest.TestCase):
    """The web layer used to drop every string argument but run/process/dir -- mill_program came empty."""

    def test_names_pass_paths_do_not(self):
        from apps.web import server
        a = server.command_args
        self.assertEqual(a("mill_program", {"program": "square_circle.nc"}), {"program": "square_circle.nc"})
        self.assertEqual(a("mill_ucs_save", {"ucs": " Стол 1 "}), {"ucs": "Стол 1"})
        self.assertEqual(a("mill_ucs_load", {"ucs": "Стол 1"}), {"ucs": "Стол 1"})
        self.assertEqual(a("mill_program", {"program": "../x.nc"}), {})
        self.assertEqual(a("mill_program", {"program": "a\\b.nc"}), {})
        self.assertEqual(a("mill_program", {"program": 5, "other": "x"}), {})
        self.assertEqual(a("mill_run", {"lift": 10}), {"lift": 10})
        self.assertEqual(a("mill_speed", {"pct": 40}), {"pct": 40})
        self.assertEqual(a("jog", {"dir": "x+", "speed": 20}), {"dir": "x+", "speed": 20})
