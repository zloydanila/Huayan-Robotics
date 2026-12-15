"""Privileged Mac worker. Only fixed Ferret captures on stdin, binary frames on fd 1."""
import math
import os
import struct
import sys
import tempfile
import time

# SDK writes its own diagnostics to stdout. Never mix them into frame bytes.
out = os.fdopen(os.dup(1), "wb", buffering=0)
os.dup2(2, 1)
import pyorbbecsdk as ob


def packet(tag, data=b"", scale=1.):
    out.write(struct.pack("<cIf", tag, len(data), scale))
    out.write(data)


def shot(ctx, mode):
    devices = ctx.query_devices()
    if devices.get_count() != 1:
        raise RuntimeError("Нужна одна Ferret. Закройте Creality Scan и проверьте USB")
    dev = devices.get_device_by_index(0)
    info = dev.get_device_info()
    if (info.get_vid(), info.get_pid()) != (0x2bc5, 0x069c):
        raise RuntimeError("Это не Ferret 2bc5:069c")
    if "calibrat" in (dev.get_current_depth_mode_name() or "").lower():
        raise RuntimeError("Ferret в режиме калибровки. Канал Y16 недоступен")
    pipe = ob.Pipeline(dev)
    cfg = ob.Config()
    for sensor, fmt in ((ob.OBSensorType.DEPTH_SENSOR, ob.OBFormat.Y16),
                        (ob.OBSensorType.IR_SENSOR, ob.OBFormat.Y8)):
        if sensor == ob.OBSensorType.IR_SENSOR and mode == b"D":
            continue
        profiles = pipe.get_stream_profile_list(sensor)
        profile = profiles.get_video_stream_profile(1280, 800, fmt, 5)
        if fmt == ob.OBFormat.Y16:
            k = profile.get_intrinsic()
        cfg.enable_stream(profile)
    cfg.set_frame_aggregate_output_mode(ob.OBFrameAggregateOutputMode.ANY_SITUATION)
    if mode == b"P":
        dev.set_int_property(ob.OBPropertyID.OB_PROP_DEPTH_PRECISION_LEVEL_INT,
                             ob.OBDepthPrecisionLevel.ZERO_POINT_ZERO_FIVE_MM.value)
    pipe.start(cfg)
    try:
        packet(b"K", struct.pack("<4d", k.fx, k.fy, k.cx, k.cy))
        start = time.monotonic()
        counts = [0, 24 if mode == b"D" else 0]
        while min(counts) < 24 and time.monotonic()-start < 12:
            pair = pipe.wait_for_frames(200)
            if pair is None or time.monotonic()-start < 3:
                continue
            for i, frame in enumerate((pair.get_depth_frame(), pair.get_ir_frame())):
                if frame is None or counts[i] >= 24:
                    continue
                scale = 1. if i else frame.get_depth_scale()
                data = memoryview(frame.get_data()).cast("B")
                if (frame.get_width(), frame.get_height(), len(data)) != (1280, 800, 1024000*(2-i)):
                    raise RuntimeError("Неверный формат кадра Ferret")
                if not math.isfinite(scale) or scale <= 0:
                    raise RuntimeError("Неверная шкала глубины")
                packet(b"I" if i else b"D", data, scale)
                counts[i] += 1
    finally:
        pipe.stop()
    packet(b"F")


with tempfile.TemporaryDirectory(prefix="ferret-usb-", dir="/private/tmp") as tmp:
    os.chdir(tmp)
    ob.Context.set_logger_to_file(ob.OBLogLevel.NONE, tmp)
    packet(b"R")
    while (mode := sys.stdin.buffer.read(1)) in (b"C", b"D", b"P"):
        try:
            shot(ob.Context(), mode)
        except Exception as exc:
            packet(b"E", str(exc).encode()[:2048])
