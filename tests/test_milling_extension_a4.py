"""Ferret и герб А4 крупнее размеченной области. Только виртуальные рука и камера."""
import json
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

import numpy as np
from fastapi.testclient import TestClient

import test_milling_scan as fixture
from test_milling_scan_extension import camera_calibration, flat_shot
from apps.mill.server import create_app
from rawshan.processes.milling import check, programs, surface_camera, ucs as U


class ExtensionA4Test(unittest.TestCase):
    def test_api_exact_arguments(self):
        service = Mock()
        with TestClient(create_app(service=service, pendant=False)) as client:
            for cmd, good, field, invalid in (
                    ("surface_extend", dict(rev=2, clearance=20), "clearance", 19),
                    ("surface_extend_start", dict(rev=3, owner=41), "owner", True),
                    ("surface_expand", dict(rev=4, x=0, y=12), "x", "0")):
                url = "/mill/api/cmd/" + cmd
                service.command.reset_mock()
                for bad in (dict(rev=1), dict(good, z=0), {**good, field: invalid}):
                    self.assertEqual(client.post(url, json=bad).status_code, 400)
                service.command.assert_not_called()
                self.assertEqual(client.post(url, json=good).status_code, 200)
                service.command.assert_called_once_with(cmd, **good)

    def test_a4_without_shift_from_short_ucs_to_new_map(self):
        t = fixture.ScanTest()
        self.addCleanup(t.doCleanups)
        t.setUp()
        self.enterContext(patch("rawshan.calib.to_base.calibration", return_value=camera_calibration()))

        def shoot(ucs, pose, cancel):
            shot = flat_shot(ucs, pose, width=240, height=200)
            # Два независимых ориентира обнаружат плоскую или зеркальную карту.
            v, u = np.indices(shot.depth.shape)
            x, y, _ = np.moveaxis(shot._project(u, v, shot.depth), -1, 0)
            for a, b, dz in ((65., 95., .4), (140., 205., -.3)):
                shot.depth -= dz * np.exp(-((x-a)**2 + (y-b)**2) / 400.)
            return shot

        capture = self.enterContext(patch.object(surface_camera, "capture", side_effect=shoot))
        m = t.m
        for n, xy in enumerate([(0, 0), (208, 0), (0, 230), (208, 230)], 1):
            t.t.touch(n, [50 + xy[0], xy[1], 0])
        m.ucs_tool()
        before = list(m.points)
        src = Path(__file__).resolve().parents[1] / "Gerb_A4/Gerb_A4_V30.nc"
        programs.save(src.name, src.read_text(encoding="utf-8"))
        m.open_program(src.name)
        with self.assertRaises(check.OutsideCutArea):
            m.start_check()
        with self.assertRaises(check.OutsideCutArea):
            t.cmd("mode", mode="precise", size=3)
        t.cmd("mode", mode="scan")
        self.assertTrue(m.survey.outside_ucs)

        t.arm.p[:] = (*U.from_ucs(m.ucs, [104, 147, 150]), *m.fixed_rpy)
        m.tick()
        t.cmd("scan")
        self.assertTrue(t.t.ticks(lambda: m.scanning is None, 3))
        t.cmd("plan", clearance=20)
        self.assertEqual(m.guide.snapshot()["extension"], "survey")
        with self.assertRaises(RuntimeError):
            t.cmd("start", owner=t.owner)
        t.cmd("extend_start", owner=t.owner)
        t.pump_guide()
        s = m.survey
        self.assertIsNone(s.candidate)
        self.assertEqual(s.quality["placement"]["delta"], [0., 0.])
        for _ in range(2):
            ext = s.quality["placement"]["extension"]
            if ext["status"] != "rescan":
                break
            t.cmd("extend", clearance=20)
            t.cmd("extend_start", owner=t.owner)
            t.pump_guide()
        ext = s.quality["placement"]["extension"]
        self.assertEqual(ext["status"], "touch", ext)
        self.assertEqual([p["n"] for p in ext["targets"]], [4, 3])
        t.cmd("extend", clearance=20)
        t.cmd("extend_start", owner=t.owner)
        for _ in range(2):
            t.pump_guide_until_wait()
            for _ in range(6):
                t.cmd("step", step=-2, owner=t.owner)
                t.pump_guide_until_wait()
            t.cmd("next", owner=t.owner)
        t.pump_guide()
        self.assertEqual(m.points, before)
        self.assertEqual(ext["status"], "confirm", t.t.last())
        json.dumps(s.snapshot(), allow_nan=False)
        frames, moves = capture.call_count, list(t.arm.moves)
        self.assertEqual(frames, s.views)
        old_files = {p: p.stat().st_mtime_ns for p in Path(s.folder).rglob("*") if p.is_file()}
        self.assertEqual(sum(f.name == "depth.npz" for f in old_files), frames)
        t.cmd("expand", x=0, y=0)
        self.assertTrue(t.t.ticks(lambda: m.scanning is None, 10))
        self.assertFalse(m.survey.outside_ucs)
        self.assertEqual(m.points[:2], before[:2])
        self.assertEqual(m.points[2:], [[50., 295., 0.], [258., 295., 0.]])
        self.assertEqual(m.zero, [0., 0., 0.])
        m._check_cut_area(m._parse()[0])
        self.assertEqual(capture.call_count, frames)
        self.assertEqual(t.arm.moves, moves)
        self.assertEqual({p: p.stat().st_mtime_ns for p in old_files}, old_files)
        self.assertIsNone(m.guide)
        self.assertEqual(m.survey.views, frames)
        reused = m.survey.reuse
        self.assertEqual(reused["frames"], frames)
        self.assertEqual(reused["added"], 0)
        self.assertEqual(reused["reason"], "")
        self.assertEqual(reused["original"], list(range(frames)))
        self.assertEqual(reused["source"], s.quality["scan_id"])
        self.assertEqual(m.survey.snapshot()["scan"]["reuse"], m.survey.reuse)
        self.assertIsNotNone(m.survey.candidate, m.survey.error)
        self.assertEqual(m.survey.quality["measured"], m.survey.quality["path_nodes"])
        self.assertEqual(m.survey.quality["conflict"], 0)
        self.assertAlmostEqual(m.survey.candidate(65., 95.), .4, delta=.02)
        self.assertAlmostEqual(m.survey.candidate(140., 205.), -.3, delta=.02)
        self.assertIsNone(m.survey.grid)
        with self.assertRaisesRegex(RuntimeError, "карту Z"):
            m.start_check()
        t.cmd("apply")
        self.assertIsNotNone(m.survey.grid)
        self.assertIsNone(m.check)
