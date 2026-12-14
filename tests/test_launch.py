"""Offline checks for process-specific desktop profiles."""
import unittest
from unittest.mock import patch

from fastapi.testclient import TestClient

from apps import launch
from apps.web.server import create_app
from apps.mill.server import create_app as mill
from rawshan.station.service import RawshanService


class Desktop(unittest.TestCase):
    def test_station_profiles(self):
        for name in ("plaster", "paint"):
            with self.subTest(name=name), patch.object(RawshanService, "start"), patch.object(RawshanService, "shutdown"):
                with TestClient(create_app("localhost", only_process=name)) as client:
                    page = client.get("/ui/")
                    self.assertIn("data-station=", page.text)
                    self.assertIn("panel.js", page.text)
                    state = client.get("/rawshan/api/state").json()
                    self.assertEqual(state["process"], name)
                    self.assertEqual([p["name"] for p in state["processes"]], [name])
                    for cmd in ("select_process", "paint_pause" if name == "plaster" else "traj_dry"):
                        self.assertEqual(client.post("/rawshan/api/cmd/"+cmd).status_code, 404)
                    self.assertEqual(client.get("/rawshan/api/milling/programs").status_code, 404)
                    self.assertEqual(client.get("/rawshan/api/walls").status_code == 404, name=="paint")
                    self.assertEqual(client.get("/ui/other").status_code, 404)

    def test_mill_entry(self):
        with TestClient(mill(service=object(), pendant=False)) as client:
            response = client.get(launch.PROFILES["mill"][1])
            self.assertIn("Поток (проба)", response.text)
            self.assertIn("Очередь MoveL", response.text)

    def test_block_second_live_profile(self):
        with patch("sys.argv", ["launch", "paint"]), patch.object(launch, "busy", side_effect=lambda p:p==8100):
            with self.assertRaises(SystemExit):
                launch.main()

    def test_unique_ports(self):
        self.assertEqual(len(set(row[0] for row in launch.PROFILES.values())), len(launch.PROFILES))
