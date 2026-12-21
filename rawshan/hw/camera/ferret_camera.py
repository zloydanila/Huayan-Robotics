"""Thin wrapper around pyorbbecsdk for the CR-Scan Ferret: synchronized
depth+color frames, aligned to the depth frame, as numpy arrays plus intrinsics.
"""
from dataclasses import dataclass
import math
import threading
import time

import numpy as np
import cv2
from pyorbbecsdk import (
    Context, Pipeline, Config, OBSensorType, OBFormat, OBPropertyID, OBFrameType, OBDepthPrecisionLevel,
)
from ahrs.filters import Madgwick

from rawshan.hw.camera.intrinsics import Intrinsics, ImuSample, RGBDFrame  # noqa: F401  (they used to live here)


class ProfileMissing(RuntimeError):
    pass


def _find_profile(sensor, fmt=None, width=None, height=None, fps=None):
    profiles = sensor.get_stream_profile_list()
    for i in range(profiles.get_count()):
        p = profiles.get_stream_profile_by_index(i).as_video_stream_profile()
        if fmt is not None and p.get_format() != fmt:
            continue
        if width is not None and p.get_width() != width:
            continue
        if height is not None and p.get_height() != height:
            continue
        if fps is not None and p.get_fps() != fps:
            continue
        return profiles.get_stream_profile_by_index(i)
    raise ProfileMissing(f"No matching stream profile (fmt={fmt}, {width}x{height}@{fps})")


@dataclass
class DepthIRFrame:
    """Stationary capture can accumulate depth and IR independently."""
    depth_mm: np.ndarray | None
    ir_gray: np.ndarray | None


def _surface_profiles(depth, ir):
    if ir is None:
        raise RuntimeError("SDK не видит ИК-сенсор Ferret. Проверьте драйвер и режим устройства")
    for fps in (20, 30, 15, 10, 5):
        try:
            return (_find_profile(depth, OBFormat.Y16, 1280, 800, fps),
                    _find_profile(ir, OBFormat.Y8, 1280, 800, fps))
        except ProfileMissing:
            continue
    raise RuntimeError("У Ferret нет общего режима глубины Y16 и ИК Y8 1280×800")


class FerretCamera:
    """Opens the Ferret, streams depth (Y16) + color (MJPG), aligned to depth."""

    def __init__(self, depth_width=1280, depth_height=800, depth_fps=30,
                 color_width=1280, color_height=800, color_fps=30,
                 ir_width=1280, ir_height=800, ir_fps=30, enable_imu=True,
                 depth_precision=None, surface_only=False, require_single=False):
        """surface_only=True selects a common 1280x800 Y16/Y8 profile.
        It omits color and IMU and read() can return partial DepthIRFrame data.

        depth_precision=None leaves the firmware default (ONE_MM) in
        place, which is what scanner_app.py/scan_engine.py are built around
        (uint16-ish mm values, saved as 16-bit PNG between scan frames).
        Pass an OBDepthPrecisionLevel (e.g. ZERO_POINT_ZERO_FIVE_MM) to get
        sub-mm precision for single-shot capture/precision testing -- that
        makes depth_mm carry sub-mm fractions, so downstream code reading it
        should treat it as float32 mm rather than assuming integer mm.
        """
        self.surface_only = surface_only
        self.ctx = Context()
        dev_list = self.ctx.query_devices()
        if dev_list.get_count() == 0:
            raise RuntimeError("No Ferret/Orbbec device found")
        if require_single and dev_list.get_count() != 1:
            raise RuntimeError("Для калибровки нужна ровно одна Ferret")
        self.device = dev_list.get_device_by_index(0)
        self.info = self.device.get_device_info()

        if depth_precision is not None:
            # Default firmware precision is ONE_MM (confirmed via
            # FerretDevice.cpp's init path): depth is quantized to whole
            # millimetres, which alone produces ~0.3-0.5mm apparent "noise"
            # in a repeated-scan std-dev test just from rounding -- not
            # actual sensor noise. Request finer quantization; falls back
            # silently (prints a warning) if the firmware/SDK build rejects
            # it rather than failing the whole camera open.
            try:
                self.device.set_int_property(OBPropertyID.OB_PROP_DEPTH_PRECISION_LEVEL_INT, depth_precision.value)
            except Exception as e:
                print(f"Warning: could not set depth precision to {depth_precision}: {e}")

        sensors = self.device.get_sensor_list()
        depth_sensor = color_sensor = ir_sensor = None
        accel_sensor = gyro_sensor = None
        for j in range(sensors.get_count()):
            s = sensors.get_sensor_by_index(j)
            if s.get_type() == OBSensorType.DEPTH_SENSOR:
                depth_sensor = s
            elif s.get_type() == OBSensorType.COLOR_SENSOR:
                color_sensor = s
            elif s.get_type() == OBSensorType.IR_SENSOR:
                ir_sensor = s
            elif s.get_type() == OBSensorType.ACCEL_SENSOR:
                accel_sensor = s
            elif s.get_type() == OBSensorType.GYRO_SENSOR:
                gyro_sensor = s
        if depth_sensor is None:
            raise RuntimeError("SDK не видит датчик глубины Ferret")
        if surface_only:
            depth_profile, ir_profile = _surface_profiles(depth_sensor, ir_sensor)
        else:
            if color_sensor is None:
                raise RuntimeError("Color sensor missing")
            depth_profile = _find_profile(depth_sensor, OBFormat.Y16, depth_width, depth_height, depth_fps)
            color_profile = _find_profile(color_sensor, OBFormat.MJPG, color_width, color_height, color_fps)
            ir_profile = _find_profile(ir_sensor, OBFormat.Y8, ir_width, ir_height, ir_fps) if ir_sensor else None

        self.pipeline = Pipeline(self.device)
        config = Config()
        config.enable_stream(depth_profile)
        if surface_only:
            from pyorbbecsdk import OBFrameAggregateOutputMode
            config.set_frame_aggregate_output_mode(OBFrameAggregateOutputMode.ANY_SITUATION)
        else:
            config.enable_stream(color_profile)
        if ir_profile is not None:
            config.enable_stream(ir_profile)
        self._has_ir = ir_profile is not None

        vsp = depth_profile.as_video_stream_profile()
        oi = vsp.get_intrinsic()
        self.intrinsics = Intrinsics(
            width=vsp.get_width(), height=vsp.get_height(),
            fx=oi.fx, fy=oi.fy, cx=oi.cx, cy=oi.cy,
        )

        self.pipeline.start(config)
        self._started = True

        # Accel/gyro come off a *separate* Pipeline/Config on the same device
        # (the depth+color+IR Pipeline above doesn't carry them) -- same
        # pattern as 01_live_viewer/live_viewer.py's imu_thread_fn. Runs on
        # its own thread since nothing here calls wait_for_frames() for it
        # from the main read() loop; read() just picks up whatever the
        # latest sample is.
        self._imu_lock = threading.Lock()
        self._imu_sample = None
        self._imu_pipeline = None
        self._imu_stop = threading.Event()
        self._imu_thread = None
        if enable_imu and not surface_only and accel_sensor is not None and gyro_sensor is not None:
            self._imu_thread = threading.Thread(target=self._imu_loop, args=(accel_sensor, gyro_sensor), daemon=True)
            self._imu_thread.start()

    def _imu_loop(self, accel_sensor, gyro_sensor):
        try:
            accel_profiles = accel_sensor.get_stream_profile_list()
            gyro_profiles = gyro_sensor.get_stream_profile_list()
            self._imu_pipeline = Pipeline(self.device)
            imu_config = Config()
            imu_config.enable_stream(accel_profiles.get_stream_profile_by_index(0))
            imu_config.enable_stream(gyro_profiles.get_stream_profile_by_index(0))
            self._imu_pipeline.start(imu_config)

            # Ferret's SDK only exposes raw ACCEL_SENSOR/GYRO_SENSOR (checked
            # the OBSensorType enum -- no ROTATION/ORIENTATION sensor type
            # exists), so there's no fused orientation to read directly.
            # rtabmap::Odometry::process() silently ignores any IMU sample
            # whose orientation quaternion isn't set ("Received IMU doesn't
            # have orientation set! It is ignored.") -- confirmed via a live
            # test where raw accel/gyro were fed in without an orientation
            # and every single frame logged that warning. Madgwick fusion
            # (ahrs library) integrates gyro and corrects drift against
            # gravity from accel to produce that missing quaternion.
            madgwick = Madgwick()
            q = np.array([1.0, 0.0, 0.0, 0.0])  # w,x,y,z identity, ahrs convention
            last_t = None

            latest_accel = latest_gyro = None
            while not self._imu_stop.is_set():
                frames = self._imu_pipeline.wait_for_frames(100)
                if frames is None:
                    continue
                af = frames.get_frame(OBFrameType.ACCEL_FRAME)
                if af is not None:
                    latest_accel = af.as_accel_frame().get_value()
                gf = frames.get_frame(OBFrameType.GYRO_FRAME)
                if gf is not None:
                    latest_gyro = gf.as_gyro_frame().get_value()
                if latest_accel is not None and latest_gyro is not None:
                    # Gyro comes out in degrees/s (matches live_viewer.py's
                    # "dps" label); both Madgwick and rtabmap_bridge's IMU
                    # expect rad/s.
                    gyr_rad = np.array([
                        math.radians(latest_gyro.x),
                        math.radians(latest_gyro.y),
                        math.radians(latest_gyro.z),
                    ])
                    acc = np.array([latest_accel.x, latest_accel.y, latest_accel.z])

                    now = time.time()
                    dt = (now - last_t) if last_t is not None else None
                    last_t = now
                    q = madgwick.updateIMU(q, gyr=gyr_rad, acc=acc, dt=dt)

                    # ahrs quaternions are (w,x,y,z); rtabmap_bridge's imu
                    # dict (and RTAB-Map's IMU constructor) expect
                    # (qx,qy,qz,qw).
                    sample = ImuSample(
                        linear_acceleration=(latest_accel.x, latest_accel.y, latest_accel.z),
                        angular_velocity=(gyr_rad[0], gyr_rad[1], gyr_rad[2]),
                        orientation=(q[1], q[2], q[3], q[0]),
                    )
                    with self._imu_lock:
                        self._imu_sample = sample
        except Exception as e:
            print(f"IMU thread error: {e}")

    def latest_imu(self):
        """Returns the most recent ImuSample, or None if IMU isn't enabled/ready yet."""
        with self._imu_lock:
            return self._imu_sample

    def device_name(self):
        return f"{self.info.get_name()} FW:{self.info.get_firmware_version()} SN:{self.info.get_serial_number()}"

    def read(self, timeout_ms=200):
        """Return RGBDFrame (DepthIRFrame for surface_only), or None on timeout.

        Does NOT use the SDK's AlignFilter: the Ferret's firmware does not
        expose a full distortion model for hardware D2C, which makes
        AlignFilter raise ("Distortion for the input stream profile is not
        found") -- consistent with the fork's README noting hardware D2C
        alignment is unsupported on this device. Depth and color are
        requested at the same 1280x800 resolution instead, which lines them
        up closely enough (same sensor head, similar FOV) for RGB-D
        odometry without a per-pixel warp.
        """
        frames = self.pipeline.wait_for_frames(timeout_ms)
        if frames is None:
            return None

        depth_frame = frames.get_depth_frame()
        if self.surface_only:
            return DepthIRFrame(self._depth_mm(depth_frame) if depth_frame is not None else None,
                                self._ir_gray(frames))
        color_frame = frames.get_color_frame()
        if depth_frame is None or color_frame is None:
            return None
        depth_mm = self._depth_mm(depth_frame)
        if depth_mm is None:
            return None
        h, w = depth_mm.shape
        cw, ch = color_frame.get_width(), color_frame.get_height()
        jpg = np.frombuffer(color_frame.get_data(), dtype=np.uint8)
        color_bgr = cv2.imdecode(jpg, cv2.IMREAD_COLOR)
        if color_bgr is None:
            return None
        if color_bgr.shape[0] != h or color_bgr.shape[1] != w:
            color_bgr = cv2.resize(color_bgr, (w, h))

        ir_gray = self._ir_gray(frames) if self._has_ir else None
        if ir_gray is None:
            ir_gray = np.zeros((h, w), dtype=np.uint8)
        elif ir_gray.shape != (h, w):
            ir_gray = cv2.resize(ir_gray, (w, h))
        return RGBDFrame(depth_mm=depth_mm, color_bgr=color_bgr, ir_gray=ir_gray,
                          timestamp_us=depth_frame.get_timestamp_us(), imu=self.latest_imu())

    @staticmethod
    def _ir_gray(frames):
        frame = frames.get_ir_frame()
        if frame is None:
            return None
        w, h = frame.get_width(), frame.get_height()
        raw = np.frombuffer(frame.get_data(), dtype=np.uint8)
        if raw.size < w*h:
            return None
        return cv2.flip(raw[:w*h].reshape(h, w), 1)

    @staticmethod
    def _depth_mm(depth_frame):
        w, h = depth_frame.get_width(), depth_frame.get_height()
        depth_raw = np.frombuffer(depth_frame.get_data(), dtype=np.uint16)
        if depth_raw.size < w * h:
            return None
        # get_depth_scale() is the SDK's own LSB-to-mm factor for this frame
        # (1.0 for the ONE_MM precision default; FerretDevice.cpp fixes
        # setDepthUnit(1.0f) in the sensor setup, but requesting a finer
        # OB_PROP_DEPTH_PRECISION_LEVEL_INT in __init__ changes what one raw
        # LSB represents). At scale==1.0 (the common case -- precision left
        # at firmware default) depth_mm stays uint16, exactly as before, so
        # scan_engine.py's 16-bit PNG frame persistence keeps working
        # unchanged. Only switches to float32 mm when a finer precision was
        # actually requested, so that precision isn't thrown away right
        # after asking for it.
        depth_scale = depth_frame.get_depth_scale()
        depth_raw_2d = depth_raw[: w * h].reshape((h, w))
        depth_mm = depth_raw_2d.copy() if depth_scale == 1.0 else depth_raw_2d.astype(np.float32) * depth_scale
        # Color comes out correctly oriented; depth comes out mirrored
        # relative to it on this SDK build (OB_PROP_*_MIRROR_BOOL doesn't
        # stick -- reads back False again on every new session even after
        # being set True). Flip depth in software to match color.
        #
        # (Briefly removed this flip while comparing depth/IR/color side by
        # side in a session where depth also happened to look noisy/grainy
        # instead of its usual clean self -- a camera restart fixed the
        # noise independently of this flip, confirming the mirroring and the
        # noise were two unrelated things. The flip is correct; restore it.)
        return cv2.flip(depth_mm, 1)

    def stop(self):
        if getattr(self, "_started", False):
            self.pipeline.stop()
            self._started = False
        if self._imu_thread is not None:
            self._imu_stop.set()
            self._imu_thread.join(timeout=1.0)
            if self._imu_pipeline is not None:
                self._imu_pipeline.stop()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.stop()
