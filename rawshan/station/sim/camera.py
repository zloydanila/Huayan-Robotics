"""The simulated Ferret: renders the scene from where the arm holds the camera.

Same face as rawshan/hw/camera/ferret_camera.FerretCamera for the station: intrinsics, read(timeout_ms)
-> frame (depth_mm float32 1280x800, colour aligned to it, IR), device_name(), stop().

The camera pose: the arm's flange pose (SimArm.read_tcp_pose) x hand-eye (calib/hand_eye.json +
color_depth.json, the same files the station uses to put scans into the robot base) -- so the scan code
sees exactly what its own calibration expects. Like the Ferret: nothing closer than 17 cm or farther than
~33.5 cm, ~0.1 mm depth noise per frame. Rendered at half resolution and scaled up (~15 frames/s).
"""
import time

import numpy as np

from rawshan.hw.camera.intrinsics import Intrinsics, RGBDFrame

FPS = 15.0
RENDER_STEP = 2                # every 2nd pixel each way, then scaled up to the full frame
DEPTH_NOISE_MM = 0.1


class SimCamera:
    intrinsics = Intrinsics(width=1280, height=800, fx=956.29, fy=956.29, cx=635.47, cy=395.57)

    def __init__(self, arm, scene, T_flange_depth=None, seed: int = 1):
        self.arm, self.scene = arm, scene
        if T_flange_depth is None:
            T_flange_depth = flange_depth_or_default()
        self.X = np.asarray(T_flange_depth, dtype=float)
        self.rng = np.random.default_rng(seed)
        self.t_next = time.monotonic()
        self._cache = None             # (pose, depth, colour, ir): the arm stands -> the same picture
        self.frames = 0

    def _intr(self):
        ci = self.intrinsics
        return dict(width=ci.width, height=ci.height, fx=ci.fx, fy=ci.fy, cx=ci.cx, cy=ci.cy)

    def camera_T(self, pose=None):
        from rawshan.calib.collect import pose_to_T
        if pose is None:
            pose = self.arm.read_tcp_pose().as_tuple()
        return pose_to_T(pose) @ self.X

    def render_now(self):
        """(depth mm, grey colour, valid) of the camera where the arm is now, full resolution, no noise."""
        import cv2
        pose = tuple(round(float(v), 4) for v in self.arm.read_tcp_pose().as_tuple())
        if self._cache is not None and self._cache[0] == pose:
            return self._cache[1:]
        ci = self.intrinsics
        d, g, ok = self.scene.render(self.camera_T(pose), self._intr(), RENDER_STEP)
        if RENDER_STEP > 1:
            d = cv2.resize(d, (ci.width, ci.height), interpolation=cv2.INTER_NEAREST)
            g = cv2.resize(g, (ci.width, ci.height), interpolation=cv2.INTER_LINEAR)
            ok = cv2.resize(ok.astype(np.uint8), (ci.width, ci.height), interpolation=cv2.INTER_NEAREST) > 0
        self._cache = (pose, d, g, ok)
        return d, g, ok

    def read(self, timeout_ms=200):
        now = time.monotonic()
        if now < self.t_next:
            time.sleep(self.t_next - now)
        self.t_next = max(self.t_next + 1.0 / FPS, time.monotonic())
        d, g, ok = self.render_now()
        depth = np.where(ok, d + self.rng.normal(0.0, DEPTH_NOISE_MM, d.shape).astype(np.float32), 0.0)
        self.frames += 1
        return RGBDFrame(depth_mm=depth.astype(np.float32), color_bgr=np.dstack([g, g, g]),
                         ir_gray=np.where(ok, 100, 0).astype(np.uint8), timestamp_us=int(time.monotonic() * 1e6))

    def device_name(self):
        return f"симуляция камеры (сцена «{self.scene.name}»)"

    def stop(self):
        pass


def flange_depth_or_default():
    """T_flange_depth from this robot's hand-eye files; without them -- the simulator's stand-in (camera
    along the flange's z, ~7 cm to the side, like the real mount)."""
    from rawshan.calib import to_base as TB
    from rawshan.scan.object.geometry import flange_depth
    from rawshan.scan.object.sim import SIM_T_FLANGE_DEPTH
    calib = TB.calibration()
    return flange_depth(calib) if calib is not None else SIM_T_FLANGE_DEPTH
