"""What a depth camera gives: intrinsics, a frame, an IMU sample. Plain data, no camera SDK -- so the
station, the scan code and the simulation (rawshan/station/sim) load on a computer without pyorbbecsdk."""
from dataclasses import dataclass

import numpy as np


@dataclass
class Intrinsics:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float


@dataclass
class ImuSample:
    linear_acceleration: tuple  # (x, y, z), m/s^2
    angular_velocity: tuple  # (x, y, z), rad/s
    orientation: tuple  # (qx, qy, qz, qw), unit quaternion from Madgwick fusion


@dataclass
class RGBDFrame:
    depth_mm: np.ndarray  # float32, HxW, millimetres (may carry sub-mm precision
    # depending on FerretCamera's depth_precision setting), 0 = invalid
    color_bgr: np.ndarray  # uint8, HxW x 3, aligned to depth's resolution
    ir_gray: np.ndarray  # uint8, HxW, raw IR (structured-light pattern visible)
    timestamp_us: int
    imu: ImuSample | None = None  # latest accel/gyro sample available at read() time, if any
