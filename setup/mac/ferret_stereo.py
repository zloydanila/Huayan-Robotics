"""Read-only Ferret stereo transport probe. Optional plane estimate is diagnostic only."""
from pathlib import Path
import os
import statistics
import sys
import tempfile
import time


def profile(pipe, sensor, fmt):
    profiles = pipe.get_stream_profile_list(sensor)
    for i in range(profiles.get_count()):
        p = profiles.get_stream_profile_by_index(i).as_video_stream_profile()
        if (p.get_width(), p.get_height(), p.get_fps(), p.get_format()) == (1280, 800, 20, fmt):
            return p
    raise RuntimeError(f"Нет ИК-профиля 1280×800 Y8 при 20 кадрах/с для {sensor}")


def measure(pipe, seconds=10, clock=time.monotonic, pairs=None):
    last_stamp = 0
    end = clock() + seconds
    counts, paired, offsets, distinct = [0, 0], 0, [], 0
    while clock() < end:
        frames = pipe.wait_for_frames(500)
        if frames is None:
            continue
        stamps, samples = [], []
        images = (frames.get_left_ir_frame(), frames.get_right_ir_frame())
        for i, frame in enumerate(images):
            if frame is None or frame.get_data_size() < 1280*800:
                continue
            sample = bytes(memoryview(frame.get_data()).cast('B')[::509])
            if not any(sample):
                continue
            counts[i] += 1
            samples.append(sample)
            stamps.append(frame.get_timestamp_us())
        if len(stamps) == 2:
            paired += 1
            distinct += samples[0] != samples[1]
            if min(stamps) > 0:
                offsets.append(abs(stamps[0]-stamps[1]))
                if (pairs is not None and len(pairs) < 8 and paired >= 30 and stamps[0] == stamps[1]
                        and stamps[0] > last_stamp and stamps[0]-last_stamp >= 500_000
                        and samples[0] != samples[1] and all(im.get_data_size() == 1280*800 for im in images)):
                    pairs.append(tuple(bytes(memoryview(im.get_data()).cast('B')) for im in images))
                    last_stamp = stamps[0]
    print(f"За {seconds} с непустых кадров слева {counts[0]}, справа {counts[1]}, "
          f"в одном наборе {paired}, с различающимися отсчётами {distinct}")
    if offsets:
        print(f"Расхождение меток времени, мкс. Медиана {statistics.median(offsets)}, максимум {max(offsets)}")
    else:
        print("Нет пар с двумя метками времени")
    return distinct >= 10 * seconds


def capture(ob, plane=None):
    ctx = ob.Context()
    devices = ctx.query_devices()
    if devices.get_count() != 1:
        raise RuntimeError("Нужна одна Ferret")
    dev = devices.get_device_by_index(0)
    info = dev.get_device_info()
    if (info.get_vid(), info.get_pid()) != (0x2bc5, 0x069c):
        raise RuntimeError("Ожидается Ferret 2bc5:069c")
    mode = dev.get_current_depth_mode_name()
    print("Текущий режим Ferret:", mode)
    if mode != "In_scene Calibration":
        raise RuntimeError("Нужен In_scene Calibration. Режим не менялся, съёмка не запущена")
    pipe = ob.Pipeline(dev)
    cfg = ob.Config()
    sensors = ob.OBSensorType
    left, right = [profile(pipe, s, ob.OBFormat.Y8) for s in (sensors.LEFT_IR_SENSOR, sensors.RIGHT_IR_SENSOR)]
    for p in (left, right):
        cfg.enable_stream(p)
    try:
        print("Параметры SDK без проверки точности:", left.get_intrinsic(), right.get_intrinsic())
        print("Смещение между ИК-камерами по SDK:", left.get_extrinsic_to(right).transform)
    except Exception as exc:
        print("Параметры стереопары недоступны:", exc)
    pairs = [] if plane else None
    if plane:
        geom = plane.geometry(left, right)
    print("Запускаю два потока Y8 1280×800 при 20 кадрах/с")
    pipe.start(cfg)
    try:
        ok = measure(pipe, pairs=pairs)
    finally:
        print("Останавливаю потоки")
        pipe.stop()
    if not ok:
        raise RuntimeError("Мало различных пар ИК")
    print("Ferret STEREO FRAMES OK. Синхронизация и глубина ещё не проверены.")
    if plane:
        plane.report(pairs, geom, raw_ferret=True)


def main():
    if sys.argv[1:] not in (["--verify"], ["--capture"], ["--plane"]):
        raise SystemExit("Используйте Ferret-stereo-check.command")
    stage = Path(__file__).resolve().parents[2] / "build" / "ferret-stereo-python"
    sys.path.insert(0, str(stage))
    with tempfile.TemporaryDirectory(prefix="ferret-stereo-", dir="/private/tmp") as tmp:
        os.chdir(tmp)
        import pyorbbecsdk as ob
        if Path(ob.__file__).resolve().parent != stage / "pyorbbecsdk":
            raise RuntimeError("Диагностический SDK не загружен")
        if sys.argv[1] == "--verify":
            print("Диагностический SDK загружен. Съёмка не запускалась.")
            return
        ob.Context.set_logger_to_file(ob.OBLogLevel.NONE, tmp)
        plane = None
        if sys.argv[1] == "--plane":
            sys.path.insert(0, str(Path(__file__).resolve().parent))
            import ferret_plane as plane
        capture(ob, plane)


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        raise SystemExit(f"Ferret: {exc}")
