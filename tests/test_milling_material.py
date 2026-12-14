"""Offline stock simulation. No camera, controller or connection to the station."""
import hashlib
import json
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from rawshan.core import paths
from rawshan.processes.milling import programs as P

HEADER = "(V30 INCLUDED ANGLE - 0.10 MM FLAT TIP)\n"
PROGRAM = HEADER + "G21 G90\nG0 Z5\nG0 X15 Y5\nG1 Z-0.32165 F120\nG2 X15 Y5 I-5 J0\nG0 Z5"


def digest(text):
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


class Material(unittest.TestCase):
    def test_raw_segment_precision_and_arc(self):
        data = P.material_program("part.nc", PROGRAM, digest(PROGRAM))
        self.assertEqual(data["tool"], {"angle": 30, "tip": 0.1})
        segments = data["segments"]
        self.assertEqual(segments[0][0:2], [3, 1])
        self.assertEqual(segments[2][7], -0.32165)
        arc = [row for row in segments if row[0] == 6]
        self.assertGreater(len(arc), 30)
        self.assertEqual(arc[0][2:5], arc[-1][5:8])
        for a,b in zip(arc, arc[1:]):
            self.assertEqual(a[5:8], b[2:5])
        self.assertEqual(segments[-1][1], 1)
        json.dumps(data, allow_nan=False)

    def test_stale_bad_empty_and_multiple_tools(self):
        with self.assertRaisesRegex(P.ProgramError, "изменился"):
            P.material_program("part.nc", PROGRAM+"\n", digest(PROGRAM))
        for text in ("M3", "G1 Z-2", PROGRAM+"\nT2 M6\nG1 X20 F300"):
            with self.assertRaises(P.ProgramError):
                P.material_program("part.nc", text, digest(text))

    def test_no_access_to_arm_or_overwriting_files(self):
        from fastapi.testclient import TestClient
        from apps.mill.server import create_app
        with tempfile.TemporaryDirectory() as tmp, patch.object(paths,"MILLING_DIR",tmp):
            P.save("part.nc", PROGRAM)
            with TestClient(create_app(service=object(),pendant=False)) as client:
                args = dict(name="part.nc", digest=digest(PROGRAM))
                r = client.get("/mill/api/material",params=args)
                self.assertEqual(r.status_code,200)
                self.assertEqual(r.json()["digest"],args["digest"])
                self.assertEqual(P.load_text("part.nc"),PROGRAM)
                P.save("part.nc", PROGRAM+"\nM5")
                self.assertEqual(client.get("/mill/api/material",params=args).status_code,400)
                args["name"]="../part.nc"
                self.assertEqual(client.get("/mill/api/material",params=args).status_code,400)

    def test_offline_file_has_all_local_assets_and_no_runtime_server(self):
        from experiments.milling.material_preview import page
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp)/"part.nc"
            src.write_text(PROGRAM,encoding="utf-8")
            html = page(src)
            self.assertIn('id="worker-source"',html)
            self.assertIn('id="program-data"',html)
            self.assertIn(digest(PROGRAM),html)
            self.assertNotIn('<script src=',html)
            self.assertNotIn('<link rel="stylesheet"',html)
            self.assertEqual(src.read_text(encoding="utf-8"),PROGRAM)

    @unittest.skipUnless(shutil.which("node"), "Нужен Node.js для теста геометрии")
    def test_worker_geometry(self):
        result = subprocess.run(["node", str(Path(__file__).with_name("milling_material.cjs"))],
                                text=True, capture_output=True, timeout=30)
        self.assertEqual(result.returncode,0,result.stderr)
