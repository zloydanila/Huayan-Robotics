"""Перенос рисунка по Ferret. Искусственные высоты, поддельный контроллер."""
import json
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

import numpy as np
from fastapi.testclient import TestClient

import test_milling_machine as fixture
from apps.mill.server import create_app
from rawshan.processes.milling import gcode, programs, scan_map as SM, scan_placement as fit


def stock(w=100, h=90):
    return [[0., 0., 0.], [w, 0., 0.], [0., h, 0.], [w, h, 0.]]


def synthetic(program=fixture.SQUARE, corners=None, zero=(0., 0., 0.)):
    return SM.ScanSurvey(gcode.parse(program), "example", zero, corners or stock(), [0.] * 6,
                         [0.] * 3, np.zeros(3))


def place(s, low, *, wide=False, omit=None, conflict=None, single=None):
    """Два согласованных ракурса с перепадом 9 мм, выборочными дефектами."""
    x, y = np.meshgrid(s._wide_x, s._wide_y) if wide else np.meshgrid(s.xe, s.ye)
    z = np.where(low(x, y), -9., 0.)
    if omit:
        z[omit(x, y)] = np.nan
    a, b = z, z.copy()
    if conflict:
        b[conflict(x, y)] += 1.
    if single:
        b[single(x, y)] = np.nan
    if wide:
        p = fit.PAD
        s._wide = [a, b]
        s.H = [t[p:-p, p:-p] for t in s._wide]
    else:
        s.H = [a, b]
    s.solve()
    return s.quality.get("placement")


class PlacementTest(unittest.TestCase):
    def test_exact_overlap_count_at_each_shift_even_for_odd_width(self):
        rng = np.random.default_rng(42)
        for size in (10, 11):
            a = rng.random((12, size)) > .3
            b = rng.random((5, 6)) > .7
            count = fit._hits(a, b)
            for j, i in np.ndindex(count.shape):
                self.assertEqual(count[j, i], (a[j:j+5, i:i+6] & b).sum())

    def test_positive_negative_and_two_edges(self):
        for low, expected in ((lambda x,y: y <= 20, [0,10]), (lambda x,y: x >= 70, [-10,0]),
                              (lambda x,y: (x <= 20) | (y <= 20), [10,10])):
            s = synthetic(zero=(20., 20., -.35))
            f = place(s, low)
            self.assertEqual(f["status"], "offer", s.error)
            self.assertEqual(f["delta"], expected)
            self.assertEqual(f["target"], [v+20 for v in expected])
            self.assertEqual(f["zero"], [20.,20.,-.35])
            self.assertIsNone(s.candidate)
            self.assertEqual(s.quality["state"], "blocked")
            json.dumps(s.snapshot(), allow_nan=False)

    def test_no_automatic_shift_without_four_trusted_corners(self):
        for corners in (stock(50,30), stock()[:3], stock()[:3]+[None], stock()[:3]+[[10,3,0]]):
            f = place(synthetic(corners=corners), lambda x,y: y <= 0)
            self.assertEqual(f["status"], "preview")
            self.assertFalse(f["inside_ucs"])

    def test_no_evidence_no_shift(self):
        f = place(synthetic(), lambda x,y: y <= 0, omit=lambda x,y: y > 30)
        self.assertEqual(f["status"], "unavailable")
        self.assertNotIn("target", f)
        s = synthetic()
        self.assertIsNone(place(s, lambda x,y: y < -100))
        self.assertIsNone(place(s, lambda x,y: y <= 15))
        self.assertIsNotNone(s.quality["edge_error"])

    def test_preview_only_on_holes_single_or_disagreement(self):
        for key in ("single", "omit", "conflict"):
            s = synthetic(corners=stock(50,40))
            defect = lambda x,y: (x == 25) & (y == 40)
            f = place(s, lambda x,y: y <= 0, **{key:defect})
            self.assertEqual(f["status"], "preview", key)
            self.assertEqual(f["delta"], [0,10])
            self.assertEqual(f[dict(single="single", omit="missing", conflict="conflicts")[key]], 1)

    def test_far_rapid_is_not_part_of_the_drawing(self):
        prog = fixture.SQUARE.replace("M30", "G0 X110 Y110\nM30")
        f = place(synthetic(prog), lambda x,y: y <= 0)
        self.assertEqual(f["bounds"], [0.,0.,50.,30.])
        self.assertEqual(f["status"], "offer")

    def test_full_a4_including_inscription_needs_larger_ucs(self):
        code = (Path(__file__).resolve().parents[1]/"Gerb_A4/Gerb_A4_V30.nc").read_text(encoding="utf-8")
        s = synthetic(code, stock(208,295))
        f = place(s, lambda x,y:y<52, wide=True)
        self.assertEqual(f["status"], "preview")
        self.assertGreater(f["delta"][1], 52)
        self.assertGreater(f["bounds"][3]+f["delta"][1], 295)
        self.assertAlmostEqual(f["outside_mm"], f["bounds"][3]+f["delta"][1]-295, places=2)
        self.assertEqual(f["delta"][0], 0.)
        self.assertIsNone(s.candidate)
        s.corners = stock(240,390)
        s.solve()
        new = s.quality["placement"]
        self.assertEqual(new["status"], "offer")
        self.assertEqual(new["target"], f["target"])
        self.assertEqual(new["missing"]+new["single"]+new["conflicts"], 0)
        s.abort_scan()
        self.assertNotIn("placement",s.quality)


class ShiftTest(unittest.TestCase):
    def setUp(self):
        self.t = fixture.MachineTest()
        self.t.setUp()
        self.addCleanup(self.t.tearDown)
        self.m = m = self.t.m
        for n, point in enumerate(((50,0,0),(150,0,0),(50,100,0),(150,100,0)), 1):
            self.t.touch(n, point)
        m.command("ucs_tool")
        m.open_program("sq.nc")
        m.zero = [8., 7., .35]
        for p in (patch.object(SM, "tip_flange", return_value=np.zeros(3)),
                  patch("rawshan.calib.to_base.calibration", return_value=np.eye(4))):
            p.start()
            self.addCleanup(p.stop)
        m.command("surface_mode",mode="scan",rev=m.surface_rev)
        self.s = s = m.survey
        s.camera_calibration = np.eye(4)
        s.shots = [Mock(info="a"), Mock(info="b")]
        s.return_pose = m._scan_pose()
        s.poses = [s.return_pose]*2
        f = place(s, lambda x,y: y <= 7)
        self.assertEqual(f["status"], "offer")
        self.args = dict(x=f["target"][0],y=f["target"][1],rev=m.surface_rev)
        self.assertEqual(f["target"],[8,17])

    def test_confirmation_only_changes_xy_and_discards_check(self):
        m = self.m
        before = m.ucs[:], m.points[:], list(self.t.arm.moves)
        m.check, m.resume_at, m._confirm = dict(digest=self.s.digest), 9, object()
        m.command("surface_shift", **self.args)
        self.assertEqual(m.zero, [8.,17.,.35])
        self.assertEqual(before, (m.ucs,m.points,list(self.t.arm.moves)))
        self.assertEqual((m.check, m.resume_at, m._confirm), (None,None,None))
        self.assertEqual((m.surface_method, m.survey.views), ("scan",0))
        self.assertEqual(m.survey.zero, m.zero)
        self.assertIsNone(m.survey.grid)
        with self.assertRaisesRegex(RuntimeError, "карту Z"):
            m.start_check()
        with self.assertRaisesRegex(RuntimeError, "уже изменилась"):
            m.command("surface_shift",**self.args)

    def test_cannot_inject_or_replay_an_xy(self):
        for bad in (dict(x=9), dict(y=None), dict(x=False),dict(rev=0)):
            with self.assertRaises(RuntimeError):
                self.m.command("surface_shift", **{**self.args, **bad})
        self.s.quality["placement"]["status"] = "preview"
        with self.assertRaises(RuntimeError):
            self.m.command("surface_shift", **self.args)
        self.assertEqual(self.m.zero,[8.,7.,.35])

    def test_moved_robot_changed_calibration_or_stale_program(self):
        self.t.arm.p[0] += 3
        with self.assertRaisesRegex(RuntimeError, "Поза"):
            self.m.command("surface_shift",**self.args)
        self.t.arm.p[0] -= 3
        with patch.object(SM, "tip_flange", return_value=np.ones(3)):
            with self.assertRaisesRegex(RuntimeError, "привязка"):
                self.m.command("surface_shift",**self.args)
        Path(programs.folder(), "sq.nc").write_text(fixture.ARCS)
        with self.assertRaisesRegex(RuntimeError, "изменил"):
            self.m.command("surface_shift",**self.args)
        self.assertEqual(self.m.zero,[8.,7.,.35])

    def test_cannot_shift_while_busy_or_after_stop(self):
        for attr, busy in (("job", {"program":"sq.nc"}), ("_check_job", {"phase":"route"})):
            with patch.object(self.m, attr, busy), self.assertRaises(RuntimeError):
                self.m.command("surface_shift", **self.args)
        with patch.object(self.m, "stop_requested", return_value=True), self.assertRaises(RuntimeError):
            self.m.command("surface_shift", **self.args)
        with patch.object(self.t.arm, "is_motion_done", return_value=False), self.assertRaises(RuntimeError):
            self.m.command("surface_shift", **self.args)
        self.assertEqual(self.m.zero,[8.,7.,.35])

    def test_api_rejects_partial_and_extra_fields(self):
        service = Mock()
        url = "/mill/api/cmd/surface_shift"
        with TestClient(create_app(service=service, pendant=False)) as c:
            for body in ({"rev":3}, {"rev":3,"x":1}, dict(self.args, z=2),
                         dict(self.args, x=True), dict(self.args, y="1")):
                self.assertEqual(c.post(url,json=body).status_code,400)
            service.command.assert_not_called()
            self.assertEqual(c.post(url,json=self.args).status_code,200)
            service.command.assert_called_once_with("surface_shift", **self.args)
