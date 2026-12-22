"""Complete table cycle with E10-L kinematics, synthetic depth and no access to hardware."""
import json
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from apps.mill import calibration as A
from rawshan.calib import auto_board as B, board, collect as C, solve as S
from rawshan.hw.arm import elfin_kinematics as kin
from rawshan.processes.milling.machine import Machine
from rawshan.station.sim.arm import SimArm

HE = C.pose_to_T([-17.5, -72.1, 6.49, -163.65, -86.5, 167.55])
CD = C.pose_to_T([19.3, -.49, 1.55, -.11, .09, -.85])
CAM = C.pose_to_T([-710., 0., 265., 180., 0., 0.])
HOME = A.pose(CAM @ S.inv(HE))
BOARD = CAM @ C.pose_to_T([-90., -67.5, 265., 0., 0., 0.])
INTR = dict(fx=241., fy=241., cx=160., cy=100., width=320, height=200)


def depth(t):
    v, u = np.indices((200, 320))
    n, d = B.D.plane_from_pose(CD @ t)
    return (d/(n[0]*(u-160)/241+n[1]*(v-100)/241+n[2])).astype(np.float32)


class Rig(SimArm):
    def __init__(self, home=HOME):
        super().__init__(home)
        self.use_kinematics(kin, (0., -45., 100., 0., 70., 0.))
        self.safe = True

    def read_state(self):
        return SimpleNamespace(moving=not self.is_motion_done(), enabled=True, powered=True, paused=False,
                               error=bool(self.fault), box_connected=True, emergency_stop=False,
                               light_curtain_tripped=not self.safe)


class Cycle(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.enterContext(patch.object(A.paths, "HANDEYE_RUNS_DIR", str(self.root)))
        (self.root/"intr.json").write_text("{}", encoding="utf-8")
        self.enterContext(patch.object(A.calib_color, "OUT_FILE", str(self.root/"intr.json")))
        self.enterContext(patch.object(A.to_base, "camera_pair", return_value=((HE, S.inv(CD)), "test")))
        self.enterContext(patch.object(A.scan_map, "tip_flange", return_value=np.array([-127., 60., 11.])))
        self.enterContext(patch.object(B, "apply_pattern", side_effect=lambda d: d))
        self.save = self.enterContext(patch.object(C, "save_pair"))
        self.w = A.Wizard()
        self.arm = Rig()
        self.m = Machine(self.arm, lambda *a: None, str(self.root/"milling.json"))
        self.m.on_connect()
        self.m._speed_pct = 100
        self.now = time.monotonic()
        self.enterContext(patch.object(time, "monotonic", side_effect=lambda: self.now))
        self.enterContext(patch.object(A.auto_capture, "capture", side_effect=self.capture))
        self.offset = {}
        self.bad_depth = None

    def capture(self, folder, n, cancel):
        t = S.inv(C.pose_to_T(self.arm.p) @ HE) @ BOARD
        t[0, 3] += self.offset.get(n, 0.)
        np.save(folder/f"pose_{n:02d}_depth.npy", depth(t) + (2. if n == self.bad_depth else 0.))
        return dict(T_cam_board=t.tolist(), corners=88, share=.98, err_px=.13, intr=dict(INTR))

    def cmd(self, name, **extra):
        args = dict(owner=12, rev=self.w.rev)
        args.update(extra)
        self.w.command(self.m, "calib_"+name, args)

    def pump(self, until):
        for _ in range(4000):
            if self.w.phase == until:
                return
            self.now += .1
            self.w.heartbeat(12)
            if self.w.thread:
                self.w.thread.join(timeout=1)
            self.w.tick(self.m)
        self.fail((until, self.w.phase))

    def preview(self):
        self.cmd("plan", radius=200)
        self.pump("preview")
        self.assertFalse(self.arm.moves)
        self.assertEqual(len(self.w.rows), 20)
        self.assertEqual(self.w.progress, 100)

    def begin(self):
        self.preview()
        self.cmd("start", gap=175, confirm=True)

    def test_e10_fits_sixteen_holds_out_four_and_returns(self):
        self.begin()
        self.pump("review")
        self.assertEqual(len(self.arm.moves), 19)
        self.assertEqual(len(self.w.samples), 20)
        self.assertFalse(self.arm.faults)
        np.testing.assert_allclose(self.arm.p, HOME, atol=.01)
        self.assertEqual(self.w.report["trained"], 16)
        self.assertEqual([p["index"] for p in self.w.report["control"]], [4, 8, 12, 16])
        self.assertLess(self.w.report["peak"]["depth_mm"], .01)
        np.testing.assert_allclose(self.w.result[0], HE, atol=.01)
        np.testing.assert_allclose(self.w.result[3], CD, atol=.01)
        self.assertTrue((self.w.folder/"validation.json").exists())
        json.dumps(self.w.snapshot(), allow_nan=False)
        self.save.assert_not_called()
        self.m.ucs, self.m.check = list(HOME), {"old": True}
        self.cmd("save", confirm=True)
        self.save.assert_called_once()
        self.assertIsNone(self.m.ucs)
        self.assertIsNone(self.m.check)
        self.assertFalse(self.w.active)
        with self.assertRaises(RuntimeError):
            self.cmd("save", confirm=True)

    def test_rejects_bad_depth_in_held_out_view(self):
        self.bad_depth = 8
        self.begin()
        with self.assertRaisesRegex(RuntimeError, "точности"):
            self.pump("review")
        self.assertGreater(self.w.report["peak"]["depth_mm"], 1.)
        self.assertLess(self.w.report["depth_mm"], .01)
        self.save.assert_not_called()

    def test_does_not_fit_on_shifted_control(self):
        self.offset[4] = 2.
        self.begin()
        with self.assertRaisesRegex(RuntimeError, "точности"):
            self.pump("review")
        self.assertGreater(self.w.report["peak"]["mm"], 1.9)
        self.assertLess(self.w.report["train_mm"], .01)
        self.save.assert_not_called()

    def test_other_tab_stale_commands_and_insufficient_gap(self):
        self.preview()
        for extra in [dict(owner=999), dict(rev=self.w.rev-1), dict(gap=self.w.plan["required"]-1),
                      dict(confirm=1), dict(confirm=False), dict(gap=float("nan"))]:
            with self.assertRaises((RuntimeError, ValueError)):
                self.cmd("start", **dict(dict(gap=175, confirm=True), **extra))
        self.assertFalse(self.arm.moves)
        self.cmd("cancel")
        self.assertFalse(self.w.active)

    def test_no_owner_heartbeat_no_move(self):
        self.begin()
        self.now += 2.1
        self.w.heartbeat(12)
        with self.assertRaisesRegex(RuntimeError, "связи"):
            self.w.tick(self.m)
        self.assertFalse(self.arm.moves)

    def test_changed_board_after_preview_no_move(self):
        self.begin()
        self.offset[1] = 3.
        with self.assertRaisesRegex(ValueError, "сместилась"):
            self.pump("moving")
        self.assertFalse(self.arm.moves)

    def test_displacement_during_series_no_return(self):
        self.begin()
        self.offset[3] = 15.
        with self.assertRaisesRegex(ValueError, "сместилась"):
            self.pump("review")
        self.assertEqual(len(self.arm.moves), 2)
        self.save.assert_not_called()

    def ringing(self, seconds):
        """После каждого перехода фланец качается по X столько секунд. Соседние чтения не совпадают."""
        read, k = self.m._read_pose, [0]

        def pose():
            p = list(read())
            if self.w.phase == "settle" and self.now - self.w.settle_from < seconds:
                k[0] += 1
                p[0] += (-.12, -.06, .06, .12, .18)[k[0] % 5]
            return tuple(p)
        self.enterContext(patch.object(self.m, "_read_pose", side_effect=pose))

    def test_waits_until_arm_stops_ringing(self):
        self.ringing(1.)
        self.begin()
        self.pump("review")
        self.assertEqual(len(self.arm.moves), 19)
        self.assertEqual(len(self.w.samples), 20)
        self.assertLess(self.w.report["peak"]["mm"], .01)

    def test_ringing_arm_stops_with_measured_motion(self):
        self.ringing(float("inf"))
        self.begin()
        with self.assertRaisesRegex(RuntimeError, r"Остановка не подтверждена за 3 с\. За 0,3 с фланец "
                                                  r"сместился на 0\.\d{3} мм и 0\.000° при допуске 0\.05 мм"):
            self.pump("review")
        self.assertEqual(len(self.arm.moves), 1)
        self.assertEqual(len(self.w.samples), 1)
        self.save.assert_not_called()

    def creeping(self, views, once=True):
        """Пока идёт снимок одного из `views`, фланец уползает на 0,1 мм по X (только первый снимок, если once)."""
        read = self.m._read_pose

        def pose():
            p = list(read())
            w = self.w
            if w.phase == "photo" and w.number in views and not (once and w.retakes):
                p[0] += .1
            return tuple(p)
        self.enterContext(patch.object(self.m, "_read_pose", side_effect=pose))

    def test_retakes_view_when_arm_creeps_during_photo(self):
        self.creeping({1, 5})
        self.begin()
        self.pump("review")
        self.assertEqual(len(self.arm.moves), 19)
        self.assertEqual(len(self.w.samples), 20)
        self.assertLess(self.w.report["peak"]["mm"], .01)

    def test_creeping_arm_stops_after_retakes_without_motion(self):
        self.creeping({1}, once=False)
        self.begin()
        with self.assertRaisesRegex(RuntimeError, r"Рука сместилась во время снимка 1 на 0\.100 мм и 0\.000° "
                                                  r"при допуске 0\.05 мм и 0\.02°\. Пересъёмок: 2"):
            self.pump("review")
        self.assertFalse(self.arm.moves)
        self.assertFalse(self.w.samples)
        self.save.assert_not_called()

    def test_gross_depth_offset_blocks_before_motion(self):
        self.bad_depth = 0
        original = self.capture

        def shifted(folder, number, cancel):
            data = original(folder, number, cancel)
            file = folder/f"pose_{number:02d}_depth.npy"
            np.save(file, np.load(file, allow_pickle=False) + 8)
            return data

        with patch.object(A.auto_capture, "capture", side_effect=shifted):
            with self.assertRaisesRegex(ValueError, "Глубина и цвет"):
                self.preview()
        self.assertFalse(self.arm.moves)

    def test_actual_controller_frame_is_verified(self):
        with patch.object(self.arm, "cps", create=True), patch.object(C, "check_rpy_convention", return_value=0.), \
                patch.object(C, "read_flange", return_value=([0.]*6, [0.]*6)):
            with self.assertRaisesRegex(RuntimeError, "нулевой TCP"):
                self.cmd("plan", radius=200)
        self.assertFalse(self.arm.moves)

    def test_overlimit_seed_blocks(self):
        with patch.object(self.arm, "read_joint_pose", return_value=(0., -35., 95., 0., .2, 5.)):
            with self.assertRaisesRegex(RuntimeError, "Исходное"):
                self.preview()
        self.assertFalse(self.arm.moves)

    def test_bad_ik_blocks_preview(self):
        self.cmd("plan", radius=200)
        with patch.object(self.arm, "inverse_kin", return_value=None):
            with self.assertRaisesRegex(RuntimeError, "Кинематика"):
                self.pump("preview")
        self.assertFalse(self.arm.moves)

    def test_stop_before_first_and_protective_trip(self):
        self.begin()
        self.pump("leg")
        self.m.stop_requested = lambda: True
        with self.assertRaises(RuntimeError):
            self.w.tick(self.m)
        self.m.stop_requested = lambda: False
        self.arm.safe = False
        with self.assertRaisesRegex(RuntimeError, "защиту"):
            self.w.tick(self.m)
        self.assertFalse(self.arm.moves)

    def test_blocks_changed_setup(self):
        self.preview()
        with patch.object(A, "signature", return_value=()):
            with self.assertRaisesRegex(RuntimeError, "привязки"):
                self.cmd("start", gap=175, confirm=True)
        self.assertFalse(self.arm.moves)

    def test_incorrect_table_and_missing_calibration(self):
        with patch.object(A.to_base, "camera_pair", return_value=(None, None)):
            with self.assertRaisesRegex(RuntimeError, "ручной"):
                self.cmd("plan", radius=200)
        c = S.inv(CAM) @ BOARD
        with self.assertRaisesRegex(ValueError, "горизонтали"):
            B.targets(np.eye(4), HE, dict(T_cam_board=c, corners=88, err_px=.2, share=.9))
        self.assertFalse(self.arm.moves)

    def test_measured_radius_bounds_all_rigid_points(self):
        rng = np.random.default_rng(20)
        for _ in range(30):
            p = rng.uniform(-90, 90, 6)
            points = rng.normal(size=(100, 3))
            points *= 200/np.linalg.norm(points, axis=1)[:, None]
            z0 = HOME[2]+points@A.U.rot(*HOME[3:])[2]
            z1 = p[2]+points@A.U.rot(*p[3:])[2]
            self.assertLessEqual(np.max(z0-z1), A.clearance(HOME, p, 200))


class Api(unittest.TestCase):
    def setUp(self):
        from apps.mill.server import create_app
        from apps.mill.service import MillService
        from fastapi.testclient import TestClient

        root = self.enterContext(tempfile.TemporaryDirectory())
        self.svc = MillService(store_file=str(Path(root)/"milling.json"))
        self.addCleanup(self.svc.shutdown)
        self.api = self.enterContext(TestClient(create_app(self.svc, pendant=False)))
        self.offline = self.enterContext(TestClient(create_app(self.svc, offline=True)))

    def test_api_validates_requests_and_rejects_offline(self):
        cmd = "/mill/api/cmd/calib_start"
        args = dict(owner=42, rev=18, confirm=True, gap=160)
        with patch.object(self.svc, "command", return_value=True) as issue:
            for extra in [dict(target=[0]*6), dict(owner=0), dict(confirm=1), dict(gap=401), dict(rev=True)]:
                self.assertEqual(self.api.post(cmd, json=dict(args, **extra)).status_code, 400)
            self.assertEqual(self.offline.post(cmd, json=args).status_code, 403)
            issue.assert_not_called()
            self.assertEqual(self.api.post(cmd, json=args).status_code, 200)
            issue.assert_called_once_with("calib_start", **args)
        self.svc.calib.image = (13, b"preview")
        self.assertEqual(self.api.get("/mill/api/calibration/13.jpg").content, b"preview")
        self.assertEqual(self.api.get("/mill/api/calibration/12.jpg").status_code, 404)

    def test_service_serializes_commands_and_halts_on_link_loss(self):
        from apps.mill import service
        arm = Rig()
        with patch.object(service, "ElfinArm", return_value=arm), patch.object(arm, "stop", wraps=arm.stop) as stop:
            self.svc.command("connect")
            for _ in range(150):
                if self.svc.status == "ready":
                    break
                time.sleep(.02)
            self.assertEqual(self.svc.status, "ready")
            wizard = self.svc.calib
            wizard.seen = time.monotonic()
            wizard.deadline = wizard.seen + 10
            wizard.expected = HOME
            wizard.paired = False
            wizard.stamp = A.signature()
            wizard.phase = "arming"
            wizard.owner = 91
            self.assertFalse(self.svc.command("jog", dir="x+", speed=2, frame=0))
            self.api.post("/mill/api/heartbeat", json=dict(owner=92))
            self.assertFalse(wizard.paired)
            wizard.seen -= 3.
            for _ in range(100):
                if stop.called:
                    break
                time.sleep(.02)
            self.assertTrue(stop.called)
            self.assertEqual(wizard.phase, "failed")
            self.assertIn("связи", wizard.label)
            self.assertFalse(arm.moves)


class BoardDetection(unittest.TestCase):
    def test_twenty_rendered_views_and_noisy_depth(self):
        views = B.targets(C.pose_to_T(HOME), HE, dict(T_cam_board=S.inv(CAM) @ BOARD,
                                                     corners=88, err_px=.2, share=.9))
        K = np.array([[890., 0., 640.], [0., 924., 400.], [0., 0., 1.]])
        printout = board.make_board().generateImage((1440, 1080))
        src = np.float32([[0, 0], [1440, 0], [1440, 1080], [0, 1080]])
        pts = np.float32([[0, 0, 0], [180, 0, 0], [180, 135, 0], [0, 135, 0]])
        run = dict(poses=[], depth_intrinsics=dict(INTR))
        depths = []
        rng = np.random.default_rng(189)
        for flange in views:
            t = S.inv(flange @ HE) @ BOARD
            pixel, _ = cv2.projectPoints(pts, cv2.Rodrigues(t[:3, :3])[0], t[:3, 3].copy(), K, None)
            h = cv2.getPerspectiveTransform(src, pixel.reshape(4, 2))
            gray = cv2.warpPerspective(printout, h, (1280, 800), borderValue=255)
            pred, n, err = board.detect(gray, K)
            run["poses"].append(dict(T_cam_board=pred.tolist(), corners=n, err_px=err,
                                     flange=A.pose(flange), share=.92))
            dep = depth(t)
            dep += rng.normal(0, .22, dep.shape)
            dep[rng.random(dep.shape) < .08] = 0
            depths.append(dep)
        report, _ = B.evaluate(run, depths)
        self.assertTrue(report["passed"], report)
        self.assertEqual(report["trained"], 16)
        self.assertEqual(len(report["control"]), 4)

    def test_real_detector_on_rendered_board(self):
        image = np.full((800, 1280), 255, np.uint8)
        image[130:670, 280:1000] = board.make_board().generateImage((720, 540))
        K = np.array([[1060., 0, 640], [0, 1060., 400], [0, 0, 1]])
        ci = SimpleNamespace(fx=1060., fy=1060., cx=640., cy=400., width=1280, height=800)
        frame = SimpleNamespace(color_bgr=cv2.cvtColor(image, cv2.COLOR_GRAY2BGR),
                                depth_mm=np.full(image.shape, 265., np.float32))
        cam = SimpleNamespace(intrinsics=ci, read=lambda timeout_ms: frame)
        with tempfile.TemporaryDirectory() as tmp, patch.object(A.calib_color, "load", return_value=(K, None)), \
                patch.object(time, "monotonic", side_effect=np.arange(0, 50, .25)):
            data = A.auto_capture.measure(cam, Path(tmp)/"test")
            self.assertGreater(data["share"], .95)
            self.assertTrue((Path(tmp)/"test.jpg").stat().st_size > 0)
        t, n, e = board.detect(image, K)
        self.assertGreaterEqual(n, 80)
        self.assertLess(e, .6)
        self.assertAlmostEqual(B.center(t)[2], 265., delta=1.)
        self.assertEqual(B.check_view(dict(T_cam_board=t, corners=n, err_px=e, share=.7), first=True).shape, (4, 4))


if __name__ == "__main__":
    unittest.main()
