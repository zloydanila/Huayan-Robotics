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
            self.assertIn('id="clearance-source"',html)
            self.assertIn('id="analyze"',html)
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

    def test_only_applied_grid_with_matching_digest(self):
        from rawshan.processes.milling.surface import Survey
        from rawshan.processes.milling.gcode import parse
        sample = PROGRAM + "\nG0 X30 Y30"
        h = digest(sample)
        survey = Survey("precise", 3, parse(sample), h, [0, 0, 0], [None]*4)
        survey.raw[:] = [[0, .1, 0], [0, .123456, 0], [0, .1, 0]]
        survey.evaluate()
        state = dict(ucs=[500, 60, 380, 0, 0, 0], fixed_rpy=[180, 0, 0], zero=[0, 0, 0],
                     program="part.nc", surface=survey.snapshot())
        def scene():
            return P.material_program("part.nc", sample, h, state)["setup"]
        self.assertIsNone(scene()["surface"])
        self.assertIn("не применена", scene()["notice"])
        survey.grid = survey.candidate
        state["surface"] = survey.snapshot()
        self.assertEqual(scene()["surface"]["z"][1][1], .123456)
        state["surface"]["mode"] = "scan"
        self.assertEqual(scene()["surface"]["z"][1][1], .123456)
        state["surface"]["viewer_ring"] = dict(bottom=[0]*5, top=[0]*5, sides=[[0, 0]]*3)
        self.assertEqual(scene()["surface"]["z"][2][2], .123456)
        state["surface"]["digest"] = "old"
        with self.assertRaisesRegex(P.ProgramError, "не соответствует"):
            scene()
        state["surface"]["digest"] = h
        state["zero"] = [5, 0, 0]
        with self.assertRaisesRegex(P.ProgramError, "За картой"):
            scene()

    @unittest.skipUnless(shutil.which("node"), "Нужен Node.js")
    def test_arm_frames_grid_and_twist_match_python(self):
        import math
        import numpy as np
        from rawshan.hw.arm import elfin_kinematics as K
        from rawshan.processes.milling import material, ucs
        # Compare wrist, elbow and flange with the existing forward model on wall and table.
        checks = []
        for frame in ([670, 230, 840, 91, 0, -91], [500, -120, 330, 0, 0, 0]):
            for surface in (dict(mode="fast"),dict(mode="auto", ready=True, digest="ok",
                            x=[0,100,200], y=[0,150,300],z=[[0,.4,.6],[.2,.7,.5],[.4,.15,-.5]])):
                state = dict(ucs=frame, fixed_rpy=[92, -.5, 178], zero=[4, 12, 0],
                             program="part.nc",surface=surface,twist={"z4":.9},
                             ucs_points=[[0,0,0],[198,-.2,0],[.4,298,0],[199,299,.9]])
                view, corr = material.setup("part.nc","ok",state)
                for x,y in ((0,0),(90,147),(193,267)):
                    z = corr.dz(x+4,y+12)
                    base = ucs.from_ucs(frame,[x+4,y+12,z-.42])
                    angles = K.ik(base + state["fixed_rpy"], [0,0,90,0,0,0])
                    self.assertIsNotNone(angles)
                    frames = K.joint_frames(angles)
                    checks.append(dict(view=view,pose=[1,0,0,0,0,x,y,z-.42],z=z,
                                       expect=[frames[i][:3,3].tolist() for i in [2,4,6]]))
        js = """
        const arm=require('./material-arm.js'),surf=require('./material-surface.js');
        console.log(JSON.stringify(JSON.parse(require('fs').readFileSync(0,'utf8')).map(c=>{
          const p=arm(c.view,c.pose);
          return [surf(c.view).height(c.pose[5],c.pose[6]),[p.elbow,p.wrist,p.flange],p.joints];
        })));
        """
        result = subprocess.run(["node","-e",js],input=json.dumps(checks),text=True,capture_output=True,
                                cwd=Path(__file__).resolve().parents[1]/"apps/mill/static",timeout=10)
        self.assertEqual(result.returncode,0,result.stderr)
        for case,(z,points,angles) in zip(checks,json.loads(result.stdout),strict=True):
            self.assertTrue(math.isclose(z,case["z"],abs_tol=1e-10))
            np.testing.assert_allclose(points,case["expect"],atol=1e-6)
            solved = K.fk_T(angles)
            np.testing.assert_allclose(solved[:3, 3], points[-1], atol=1e-6)
            np.testing.assert_allclose(solved[:3, :3], case["view"]["flange"], atol=1e-8)

    def test_archive_uses_only_geometry_and_never_resets_saved_zero(self):
        from experiments.milling.material_preview import page
        state=dict(ucs=[600, 230, 800, 90, 0, -90], zero=[5, 30, -2.35], program="part.nc",
                   ucs_mode="tool",live={"flange":[600,220,820,92,0,178]},surface={"mode":"fast"},
                   twist={"z4":.9},ucs_points=[[0,0,0],[200,0,0],[0,295,0],[200,295,.9]],
                   messages=["internal-station-text"])
        with tempfile.TemporaryDirectory() as tmp:
            src, config=Path(tmp)/"part.nc", Path(tmp)/"station.json"
            src.write_text(PROGRAM,encoding="utf-8")
            config.write_text(json.dumps({"machine":state}),encoding="utf-8-sig")
            html=page(src,config,True)
            self.assertNotIn("internal-station-text",html)
            self.assertIn('"ucsZero":true',html)
            self.assertIn('"zero":[0.0,0.0,0.0]',html)
            self.assertIn('"zero":[5,30,-2.35]',page(src,config))
            self.assertEqual(json.loads(config.read_text(encoding="utf-8-sig"))["machine"],state)

    def test_servo_clock_and_tip_from_selected_period(self):
        import base64
        import numpy as np
        state = dict(mode="servo", program="part.nc", fixed_rpy=[90, 0, 180],
                     ucs=[660, 200, 760, 90, 0, -90], zero=[0, 0, 0],
                     live={"flange": [640, 200, 760, 90, 0, 180]})
        for dt in (10, 20, 40):
            plan = P.material_program("part.nc", PROGRAM, digest(PROGRAM), state, period_ms=dt)["playback"]
            self.assertTrue(plan["liveStart"])
            self.assertEqual(plan["period"], dt)
            rows = np.frombuffer(base64.b64decode(plan["data"]), dtype="<i4").reshape((-1, 4))
            self.assertEqual(len(rows), plan["count"])
            np.testing.assert_array_equal(rows[0], [1, 0, 0, 200000])
            np.testing.assert_allclose(rows[-1, 1:]/10000, [15, 5, 5], atol=.0002)
            self.assertAlmostEqual(rows[:, 3].min()/10000, -.32165, places=3)
            if dt == 10:
                fast = plan["data"]
            else:
                self.assertEqual(fast, plan["data"])
        exported = P.material_program("part.nc", PROGRAM, digest(PROGRAM), state,
                                      period_ms=40, review=True)["playback"]
        self.assertEqual(exported["data"], fast)
        self.assertNotIn("review", exported)
        with self.assertRaises(P.ProgramError):
            P.material_program("part.nc", PROGRAM, digest(PROGRAM), state, period_ms=8, lift_mm=10)
        air = P.material_program("part.nc", PROGRAM, digest(PROGRAM), state, lift_mm=10)["playback"]
        self.assertEqual(air["lift"], 10)
        self.assertGreater(np.frombuffer(base64.b64decode(air["data"]), dtype="<i4")[3::4].min(), 0)

    def test_servo_refusal_still_exposes_unsafe_g0_in_source(self):
        text = PROGRAM.replace("G2 X15 Y5 I-5 J0", "G0 X16 Y5")
        d = P.material_program("part.nc", text, digest(text), {"mode": "servo"})
        self.assertIsNone(d["playback"])
        self.assertIn("G0", d["setup"]["notice"])
        self.assertTrue(any(seg[1] and seg[4] < 0 and seg[2] != seg[5] for seg in d["segments"]))
        self.assertIsNone(P.material_program("part.nc", PROGRAM, digest(PROGRAM))["playback"])

    def test_offline_servo_snapshot_with_dwell(self):
        text = PROGRAM.replace("G0 X15", "G4 P0.3\nG0 X15")
        plan = P.material_program("part.nc", text, digest(text), dict(mode="servo", run={"servo": {
            "period_ms": 20}}))["playback"]
        self.assertEqual(plan["period"], 20)
        self.assertFalse(plan["liveStart"])
        self.assertGreater(plan["count"], 16)
