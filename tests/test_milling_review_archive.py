"""Диагностика после изменения UCS. Ни камера, ни контроллер не нужны."""
import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch
from zipfile import ZipFile

import numpy as np

import test_milling_scan_reuse as fixture


class ReuseArchive(unittest.TestCase):
    def setUp(self):
        self.case = fixture.ReuseTest()
        self.addCleanup(self.case.doCleanups)
        self.case.setUp()

    def archive(self):
        m = self.case.m
        self.case.t.cmd("apply")
        m.trace_root = self.enterContext(tempfile.TemporaryDirectory())
        m.check = dict(digest=m.survey.digest)
        m.job = dict(program=m.program, lift=0, from_line=0, start_pose=self.case.home,
                     cur=0, cmds=[], t0=time.monotonic(), paused=False, prompt=None, held=False)
        m._trace_begin()
        self.assertIsNotNone(m.trace, m.trace_error)
        m._trace_end("test")
        m.trace.worker.join(5)
        self.assertTrue(m.trace.ready, m.trace.error)
        return self.enterContext(ZipFile(m.trace.path))

    def test_retained_only_after_replacement(self):
        c = self.case
        c.prepare(dark=0)
        c.old._retaken = {0: 2}
        # Сдвиг вдоль X даёт разную привязку в исходной и новой UCS.
        c.m.ucs = list(c.m.ucs)
        c.m.ucs[0] += 1.
        c.m.survey.ucs = list(c.m.ucs)
        s = c.transfer()
        self.assertEqual(s.reuse["original"], [1, 2])
        self.assertIsNone(s.folder)
        z = self.archive()
        self.assertEqual(len([n for n in z.namelist() if n.endswith(".npz")]), 2)
        self.assertEqual(json.loads(z.read("scan/reuse.json"))["frames"], [1, 2])
        for i, original in enumerate([1, 2]):
            source = Path(c.old.folder, f"shot_{original:02d}")
            self.assertEqual(z.read(f"scan/shot_{i:02d}/depth.npz"), (source / "depth.npz").read_bytes())
            meta = json.loads(z.read(f"scan/shot_{i:02d}/meta.json"))
            np.testing.assert_allclose(np.asarray(meta["transform"])[:3, 3], s.shots[i].t)
            self.assertEqual(meta["source_transform"], json.loads((source / "meta.json").read_text())["transform"])
            self.assertNotEqual(meta["transform"], meta["source_transform"])
        self.assertEqual(json.loads(z.read("summary.json"))["notes"], [])

    def test_reuse_plus_two_new_captures(self):
        c = self.case
        c.prepare()
        s = c.transfer()
        c.run_extra()
        self.assertEqual(s.views, 5)
        z = self.archive()
        self.assertEqual(len([n for n in z.namelist() if n.endswith(".npz")]), 5)
        self.assertEqual(json.loads(z.read("scan/reuse.json")), json.loads(Path(s.folder, "reuse.json").read_text()))
        for i in range(5):
            src = Path(c.old.folder if i < 3 else s.folder, f"shot_{i:02d}", "depth.npz")
            self.assertEqual(z.read(f"scan/shot_{i:02d}/depth.npz"), src.read_bytes())
        self.assertEqual(json.loads(z.read("summary.json"))["notes"], [])

    def test_missing_source_is_reported_without_invalidating_trace(self):
        c = self.case
        c.prepare(dark=0)
        c.transfer()
        Path(c.old.folder, "shot_01", "depth.npz").rename(Path(c.old.folder, "missing.npz"))
        # На Windows создание реальной ссылки может требовать привилегий.
        linked = Path(c.old.folder, "shot_02")
        is_link = Path.is_symlink
        with patch.object(Path, "is_symlink", lambda p: p == linked or is_link(p)):
            z = self.archive()
        self.assertNotIn("scan/shot_02/meta.json", z.namelist())
        self.assertNotIn("scan/shot_02/depth.npz", z.namelist())
        self.assertNotIn("scan/shot_01/depth.npz", z.namelist())
        self.assertIn("shot_01/depth.npz", str(json.loads(z.read("summary.json"))["notes"]))
        self.assertIn("scan/shot_00/depth.npz", z.namelist())
