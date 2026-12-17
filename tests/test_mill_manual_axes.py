"""One physical meaning for a part-axis button, a corner transfer and a loaded UCS."""
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from fastapi.testclient import TestClient
import numpy as np

from apps.mill.service import MillService
from apps.mill.server import create_app
import test_milling_machine as fixture
from rawshan.processes.milling import ucs, programs


class ManualAxes(unittest.TestCase):
    def setUp(self):
        self.rig = fixture.MachineTest()
        self.rig.setUp()
        self.addCleanup(self.rig.tearDown)
        self.m = self.rig.m
        self.m.open_program("sq.nc")
        self.m._store["tool_axis_src"] = "touches"
        self.rig.arm.p[:] = (300, 10, 100, 180, 0, 0)
        self.m.tick()

    def teach_rotated(self):
        self.rig.touch(1, (300, 10, 100))
        self.rig.touch(2, (247, 10, 100))
        self.rig.touch(3, (300, -56, 100))
        self.m.zero = [1., 2., -1.]
        self.m.command("tool_axis_from_points")
        self.assertEqual(self.m.zero, [0., 0., 0.])
        self.assertEqual(self.m.ucs[:3], [300, 10, 100])
        np.testing.assert_allclose(self.m.snapshot()["jog_rot"], np.diag([-1, -1, 1]), atol=1e-6)

    def test_auto_level_jog_and_first_leg_agree_without_tilt_drift(self):
        from rawshan.processes.milling.setup_walk import SetupGuide
        self.rig.arm.p[3:] = (180., 1., 0.)
        self.m.tick()
        self.m.command("part_frame", kind="table", turn=0)
        self.assertGreater(abs(self.m.jog_axes()[2, 0]), .01)
        for turn, direction in ((0, [1,0,0]), (90, [0,1,0]), (180, [-1,0,0]), (270, [0,-1,0])):
            old = self.m.axes_rev
            self.m.command("part_frame", kind="level", turn=turn)
            self.assertNotEqual(self.m.axes_rev, old)
            rot = self.m.jog_axes()
            np.testing.assert_array_equal(rot[:, 0], direction)
            np.testing.assert_array_equal(rot[:, 2], [0,0,1])
            self.assertTrue(self.m.snapshot()["part_axes"]["level"])
            plan = SetupGuide(self.m, "level", 0, 20, turn)
            np.testing.assert_array_equal(plan.axes["rot"], rot)
            self.assertFalse(self.rig.arm.moves or self.m.job or self.m.ucs)
        self.assertIsNone(self.m.points[0])

    def test_level_refuses_invalid_tool_or_measured_ucs(self):
        self.rig.arm.p[3:] = (180., 2.1, 0.)
        with self.assertRaisesRegex(RuntimeError, "отклонена"):
            self.m.command("part_frame", kind="level", turn=90)
        self.assertIsNone(self.m.part_axes)
        self.rig.arm.p[3:] = (180., 0., 0.)
        self.m._store.pop("tool_axis_src")
        with self.assertRaisesRegex(RuntimeError, "трём"):
            self.m.command("part_frame", kind="level", turn=90)
        self.teach_rotated()
        with self.assertRaisesRegex(RuntimeError, "касаниями"):
            self.m.command("part_frame", kind="level", turn=90)
        self.assertFalse(self.rig.arm.moves or self.m.job)

    def test_manual_table_preview_and_transfer_agree(self):
        for turn, direction in ((0, [1,0,0]), (90, [0,1,0]), (180, [-1,0,0]), (270, [0,-1,0])):
            with self.subTest(turn=turn):
                previous = self.m.axes_rev
                self.m.command("part_frame", kind="table", turn=turn)
                self.assertGreater(self.m.axes_rev, previous)
                self.m.command("ucs_point", n=1)
                self.assertEqual(self.m.snapshot()["part_axes"]["turn"], turn)
                R = self.m.jog_axes()
                np.testing.assert_allclose(R[:, 0], direction, atol=1e-6)
                np.testing.assert_allclose(R[:, 2], [0,0,1], atol=1e-6)
                self.m.command("ucs_goto", n=2)
                moves = self.m.job["cmds"]
                np.testing.assert_allclose(moves[0]["to"][:3], [300, 10, 110])
                np.testing.assert_allclose(moves[-1]["to"][:3], np.array([300, 10, 105])+53*R[:, 0])
                self.m.stop()

    def test_reloaded_ucs_cannot_be_flipped_by_confirming_cutter_direction(self):
        self.teach_rotated()
        self.m.ucs_save("Стол 180")
        self.m.ucs_load("Стол 180")
        self.m.command("part_frame", kind="ucs", turn=0)
        previous = self.m.axes_rev
        with self.assertRaisesRegex(RuntimeError, "касаниями"):
            self.m.command("part_frame", kind="table", turn=0)
        self.assertEqual(self.m.axes_rev, previous)
        self.m.command("ucs_goto", n=2)
        np.testing.assert_allclose(self.m.job["cmds"][-1]["to"][:3], [247,10,105], atol=.001)
        self.m.stop()
        self.rig.touch(1, (300, 10, 100))
        self.assertIsNone(self.m.ucs)
        np.testing.assert_allclose(self.m.jog_axes()[:, 0], [-1,0,0], atol=1e-6)

    def test_actual_diagonal_axes_win_over_preliminary_axes(self):
        self.m.command("part_frame", kind="table", turn=0)
        self.rig.touch(1, (300, 10, 100))
        self.rig.touch(2, (260, -30, 100))
        self.rig.touch(3, (340, -30, 100))
        self.m.command("ucs_tool")
        R = self.m.jog_axes()
        np.testing.assert_allclose(R[:, 0], [-2**-.5, -2**-.5, 0], atol=1e-5)
        self.m.command("ucs_goto", n=2)
        end = self.m.job["cmds"][-1]["to"][:3]
        np.testing.assert_allclose(ucs.to_ucs(self.m.ucs, end), [53, 0, 5], atol=.001)

    def test_invalid_manual_axis_cannot_start(self):
        for kind, turn in (("wall", 180), ("table", -90), ("table", True), ("ucs", 0)):
            with self.assertRaises(RuntimeError):
                self.m.command("part_frame", kind=kind, turn=turn)
        self.assertIsNone(self.m.part_axes)
        self.assertFalse(self.rig.arm.moves or self.m.job)

    def test_table_cannot_claim_downward_clearance(self):
        self.rig.arm.p[3:] = (0., 0., 0.)
        self.m.tick()
        with self.assertRaisesRegex(RuntimeError, "смотреть вниз"):
            self.m.command("part_frame", kind="table", turn=180)
        self.assertIsNone(self.m.part_axes)
        self.assertFalse(self.rig.arm.moves or self.m.job)

    def test_saved_offset_is_preserved_until_explicit_reset(self):
        self.teach_rotated()
        self.m.zero = [1., 2., -.1]
        self.m.ucs_save("Со смещением")
        self.m.zero = [0., 0., 0.]
        self.m.ucs_load("Со смещением")
        self.assertEqual(self.m.zero, [1., 2., -.1])
        self.m.command("zero_reset")
        self.assertEqual(self.m.zero, [0., 0., 0.])
        self.assertFalse(self.rig.arm.moves or self.m.job)

    def test_square_z0_published_example(self):
        path = Path(__file__).resolve().parents[1]/"examples/milling/Square_20x20_D3_Z0_SIM.nc"
        self.teach_rotated()
        self.m.open_program(programs.save(path.name, path.read_text(encoding="ascii")))
        self.m.command("check")
        self.assertTrue(self.rig.ticks(lambda: self.m.check is not None, 2), self.rig.last())
        self.assertEqual(self.m.check["worst"], "ok")
        self.assertEqual(self.m.check["min_z"], 0.)
        self.assertFalse(self.rig.arm.moves or self.m.job)


class AxesApi(unittest.TestCase):
    def test_manual_routes_and_part_jog_must_include_revision(self):
        with tempfile.TemporaryDirectory() as folder:
            service = MillService(store_file=str(Path(folder)/"test.json"))
            self.addCleanup(service.shutdown)
            with TestClient(create_app(service, pendant=False)) as client, patch.object(service, "command", return_value=True) as command:
                for name, args in (("part_frame", dict(kind="table", turn=180)),
                                   ("part_frame", dict(kind="level", turn=90)),
                                   ("ucs_goto", dict(n=2)),
                                   ("jog", dict(dir="x+", speed=2, frame=1)),
                                   ("jog_step", dict(dir="y+", speed=2, frame=1, dist=.1))):
                    url = "/mill/api/cmd/"+name
                    self.assertEqual(client.post(url, json=args).status_code, 400)
                    for bad in (False, None, -1, 1.5, "1"):
                        self.assertEqual(client.post(url, json=dict(args, axes_rev=bad)).status_code, 400)
                    self.assertEqual(client.post(url, json=dict(args, axes_rev=123)).status_code, 200)
                    command.assert_called_with(name, **args, axes_rev=123)
                for turn in (45, True, 90., "0"):
                    self.assertEqual(client.post("/mill/api/cmd/part_frame",
                                                json=dict(kind="table", turn=turn, axes_rev=123)).status_code, 400)

    def test_positive_x_hold_uses_negative_base_x_on_rotated_table(self):
        import test_mill_service
        t = test_mill_service.MillServiceTest()
        t.setUp()
        self.addCleanup(t.tearDown)
        t.connect()
        t.arm.p[:] = (300., 10., 100., 180., 0., 0.)
        rev = t.svc.machine.axes_rev
        t.svc.command("part_frame", kind="table", turn=180, axes_rev=rev)
        self.assertTrue(t.wait(lambda s: s["machine"]["axes_rev"] != rev))
        with patch.object(t.arm, "set_speed_vector") as move:
            t.svc.command("jog", frame=1, speed=2, dir="x+", axes_rev=t.svc.machine.axes_rev)
            self.assertTrue(t.wait(lambda s: move.called))
            self.assertEqual(move.call_args.args[0], {0: -2.0})
            t.svc.command("jog_stop")

    def test_late_jog_never_uses_another_axis(self):
        import test_mill_service
        t = test_mill_service.MillServiceTest()
        t.setUp()
        self.addCleanup(t.tearDown)
        t.connect()
        old = t.svc.machine.axes_rev
        with patch.object(t.arm, "set_speed_vector") as move:
            t.svc.command("part_frame", axes_rev=old)
            t.svc.command("jog", frame=1, speed=2, dir="x+", axes_rev=old)
            t.wait(lambda s:t.said(s, "Оси детали изменились"))
            move.assert_not_called()
