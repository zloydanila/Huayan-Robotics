"""Processes on the station: picking one on the website, commands routed to the active one, a scan read
the active process's way, the server's whitelist built from the registry. Fake arm + camera (~5 s)."""
import os
import tempfile
import time
import unittest

import numpy as np

import fakes
from fakes import S
from rawshan.processes import registry


def _messages(svc, n=4):
    return " | ".join(fakes.last_messages(svc, n))


class ProcessSelection(unittest.TestCase):
    def setUp(self):
        self.svc, self.arm = fakes.make_service(calibrated=True)

    def tearDown(self):
        self.svc.shutdown()

    def _run(self, name, **kw):
        self.svc.command(name, **kw)
        time.sleep(0.4)

    def test_plaster_is_the_default_and_all_processes_are_listed(self):
        snap = self.svc.snapshot()
        self.assertEqual(snap["process"], "plaster")
        self.assertEqual([p["name"] for p in snap["processes"]], ["plaster", "milling", "paint"])
        self.assertTrue(next(p for p in snap["processes"] if p["name"] == "plaster")["uses_wall_scan"])
        self.assertIn("traj_view", snap)                     # plaster's own key in the state

    def test_select_another_process(self):
        self._run("select_process", process="paint")
        snap = self.svc.snapshot()
        self.assertEqual(snap["process"], "paint")
        self.assertNotIn("traj_view", snap)                  # plaster's keys go with it
        self.assertIn("Покраска", _messages(self.svc))

    def test_unknown_process_is_refused(self):
        self._run("select_process", process="welding")
        self.assertEqual(self.svc.snapshot()["process"], "plaster")
        self.assertIn("нет процесса", _messages(self.svc))

    def test_no_switch_while_an_arm_job_runs(self):
        self.svc._arm_moving = lambda: True                  # a jog / hold / job in progress
        self._run("select_process", process="milling")
        self.assertEqual(self.svc.process.name, "plaster")
        self.assertIn("рука занята", _messages(self.svc))

    def test_a_process_command_needs_its_process(self):
        self._run("select_process", process="milling")
        self._run("traj_dry", run="20261126_104620")
        self.assertIn("процесса «Штукатурка», выберите его", _messages(self.svc))

    def test_wall_scan_commands_only_for_a_process_that_scans_walls(self):
        self._run("select_process", process="milling")
        self._run("corner", n=1)
        self.assertIn("скан стены не используется", _messages(self.svc))
        self.assertIsNone(self.svc._corners[0])
        self._run("select_process", process="plaster")
        self._run("corner", n=1)
        self.assertIsNotNone(self.svc._corners[0])


class ScanReadByTheProcess(unittest.TestCase):
    """_finish_scan saves heightmap.npz itself and lets the active process make the numbers + picture."""

    def _hm(self):
        u, v = np.meshgrid(np.linspace(0, 1, 120), np.linspace(0, 1, 80))
        h = (2.0 * np.sin(6 * u) * np.cos(4 * v)).astype(np.float32)
        h[:, :6] = -80.0                                     # an opening (deeper than 50 mm): "not the wall" for plastering
        return dict(heightmap_mm=h, extent_mm=(0.0, 240.0, 0.0, 160.0),
                    stats=dict(std_mm=float(np.nanstd(h)), p05_mm=-2.0, p95_mm=2.0, min_mm=-80.0, max_mm=2.0))

    def test_default_and_plaster(self):
        from rawshan.processes.base import Process
        from rawshan.processes.plaster.process import PlasterProcess
        for cls in (Process, PlasterProcess):
            d = tempfile.mkdtemp(prefix="rawshan_proc_")
            result = {}
            cls(station=None).on_scan_saved(d, self._hm(), result)
            self.assertTrue(os.path.isfile(os.path.join(d, "heightmap.png")), cls.__name__)
            self.assertIn("std_mm", result)
            if cls is PlasterProcess:
                plaster_std = result["std_mm"]
            else:
                plain_std = result["std_mm"]
        self.assertLess(plaster_std, plain_std)              # plastering leaves the not-wall strip out


class Registry(unittest.TestCase):
    def test_commands_belong_to_one_process(self):
        cmds = registry.commands()
        self.assertEqual(cmds["traj_dry"], {"run", "layer", "width", "pass_mm", "plumb"})
        self.assertEqual(registry.owner("traj_dry").name, "plaster")
        self.assertIsNone(registry.owner("connect"))

    def test_server_whitelist_comes_from_the_registry(self):
        from apps.web import server
        self.assertIn("traj_dry", server.ALLOWED_COMMANDS)
        self.assertIn("select_process", server.ALLOWED_COMMANDS)
        self.assertEqual(server.COMMAND_ARGS["traj_dry"], registry.commands()["traj_dry"])

    def test_server_passes_only_known_process_names(self):
        import warnings
        warnings.filterwarnings("ignore", category=DeprecationWarning)
        from fastapi.testclient import TestClient
        from apps.web import server
        sent = []

        class Svc:
            def heartbeat(self):
                pass

            def command(self, name, **kw):         # the real signature: a "name" argument would clash
                sent.append((name, kw))
        app = server.create_app("127.0.0.1", with_robot=False)
        c = TestClient(app)
        app.state.service = Svc()
        c.post("/rawshan/api/cmd/select_process", json={"process": "paint"})
        c.post("/rawshan/api/cmd/select_process", json={"process": "../../etc"})
        c.post("/rawshan/api/cmd/select_process", json={"process": 3})
        self.assertEqual(sent, [("select_process", {"process": "paint"}), ("select_process", {}), ("select_process", {})])


if __name__ == "__main__":
    unittest.main()
