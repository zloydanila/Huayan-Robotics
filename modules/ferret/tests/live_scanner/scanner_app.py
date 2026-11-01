"""Минимальное приложение 3D-сканера для камеры CR-Scan Ferret: старт/стоп
скана, живой просмотр цвета+глубины и статистики, затем сохранение mesh и
облака точек.

Это не полноценное приложение с мастером как в CrealityScan — это тестовый
стенд движка захвата + трекинга + слияния: достаточно управления, чтобы
отсканировать объект или стену и получить пригодный mesh/облако точек, с
коррекцией дрифта через loop closure на длинных сканах.

Управление (фокус на окне предпросмотра):
  s = старт/пауза сканирования
  f = закончить скан (оптимизация pose graph, повторное слияние, сохранение) и выйти
  q = выйти без сохранения
"""
import os
import sys
import time
import logging
import argparse

import numpy as np
import cv2
import open3d as o3d

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))  # modules/ferret/ for ferret_camera.py

from ferret_camera import FerretCamera
from scan_engine import ScanEngine

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SCANS_DIR = os.path.join(SCRIPT_DIR, "scans")

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(message)s",
    datefmt="%H:%M:%S",
    stream=sys.stdout,
)
log = logging.getLogger("scanner")

PROJECTOR_WARMUP_SEC = 8.0  # проектору структурированного света нужно 5-8 сек, чтобы глубина заполнилась
LIVE_MODEL_REFRESH_EVERY = 30  # обновлять окно с 3D-моделью раз в N принятых кадров (extract_point_cloud растёт по мере скана и не бесплатна)


def depth_to_color(depth_mm, max_mm=4000):
    d = np.clip(depth_mm, 0, max_mm)
    norm = cv2.normalize(d, None, 0, 255, cv2.NORM_MINMAX, dtype=cv2.CV_8U)
    colored = cv2.applyColorMap(norm, cv2.COLORMAP_JET)
    colored[depth_mm == 0] = (0, 0, 0)
    return colored


def draw_hud(canvas, lines, origin=(10, 25), color=(0, 255, 0)):
    x, y = origin
    for line in lines:
        cv2.putText(canvas, line, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 1, cv2.LINE_AA)
        y += 22


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", default=None, help="Имя скана (по умолчанию — метка времени)")
    ap.add_argument("--volume-length", type=float, default=2.0, help="Размер стороны куба сцены в метрах")
    ap.add_argument("--live-voxel-resolution", type=int, default=160,
                     help="Разрешение TSDF для живого предпросмотра во время скана (грубое, быстрое)")
    ap.add_argument("--final-voxel-resolution", type=int, default=512,
                     help="Разрешение TSDF для финальной пересборки при сохранении (детальное, медленное)")
    ap.add_argument("--keyframe-every", type=int, default=15)
    args = ap.parse_args()

    scan_name = args.name or time.strftime("scan-%Y%m%d-%H%M%S")
    scan_dir = os.path.join(SCANS_DIR, scan_name)
    frames_dir = os.path.join(scan_dir, "frames")
    os.makedirs(scan_dir, exist_ok=True)

    log.info("Открываю камеру Ferret...")
    cam = FerretCamera()
    log.info("Устройство: %s", cam.device_name())
    log.info("Интринсики глубины: %s", cam.intrinsics)

    engine = ScanEngine(cam.intrinsics, frames_dir,
                         volume_length=args.volume_length,
                         live_voxel_resolution=args.live_voxel_resolution,
                         final_voxel_resolution=args.final_voxel_resolution,
                         keyframe_every=args.keyframe_every)
    log.info("Объём сцены: куб %.1fx%.1fx%.1fм, живой voxel=%.1fмм, финальный voxel=%.1fмм",
             args.volume_length, args.volume_length, args.volume_length,
             engine.voxel_length * 1000, args.volume_length / args.final_voxel_resolution * 1000)

    log.info("Жду прогрева проектора структурированного света (~%.0f сек)...", PROJECTOR_WARMUP_SEC)
    t_warmup_start = time.time()
    warmed_up = False
    last_warmup_log = 0.0

    scanning = False
    t_scan_start = None
    last_fps_t = time.time()
    frame_tick = 0
    fps_val = 0.0
    last_live_model_frame = 0

    log.info("Открываю окно живой 3D-модели (можно вращать мышью во время скана)...")
    live_vis = o3d.visualization.Visualizer()
    live_vis.create_window(window_name="Ferret 3D Scanner — накопленная модель", width=900, height=700)
    live_cloud = o3d.geometry.PointCloud()
    live_vis.add_geometry(live_cloud)
    live_model_has_points = False

    log.info("Готово. Окно предпросмотра должно получить фокус для управления:")
    log.info("  s = старт/пауза сканирования | f = закончить и сохранить | q = выйти без сохранения")

    try:
        while True:
            frame = cam.read(timeout_ms=200)
            if frame is None:
                continue

            frame_tick += 1
            now = time.time()
            if now - last_fps_t >= 1.0:
                fps_val = frame_tick / (now - last_fps_t)
                frame_tick = 0
                last_fps_t = now

            if not warmed_up:
                valid_ratio = float(np.count_nonzero(frame.depth_mm)) / frame.depth_mm.size
                elapsed_warmup = now - t_warmup_start
                if elapsed_warmup >= PROJECTOR_WARMUP_SEC and valid_ratio > 0.3:
                    warmed_up = True
                    log.info("Проектор прогрелся, глубина заполнена (%.0f%% валидных пикселей). Можно сканировать.",
                             valid_ratio * 100)
                elif now - last_warmup_log >= 1.0:
                    last_warmup_log = now
                    log.info("Прогрев: %.0fс / %.0fс, валидных пикселей глубины: %.0f%% (нужно > 30%%)",
                             elapsed_warmup, PROJECTOR_WARMUP_SEC, valid_ratio * 100)

            if scanning and warmed_up:
                was_lost = engine.is_tracking_lost
                accepted = engine.process_frame(frame.depth_mm, frame.color_bgr)
                if engine.is_tracking_lost and not was_lost:
                    log.warning("ТРЕКИНГ ПОТЕРЯН! Верни камеру туда, где сканирование ещё совпадало.")
                elif was_lost and not engine.is_tracking_lost and accepted:
                    log.info("Трекинг восстановлен (релокализация), сканирование продолжается.")

                if engine.stats.frames_accepted - last_live_model_frame >= LIVE_MODEL_REFRESH_EVERY:
                    last_live_model_frame = engine.stats.frames_accepted
                    fresh = engine.extract_point_cloud()
                    if len(fresh.points) > 0:
                        live_cloud.points = fresh.points
                        live_cloud.colors = fresh.colors
                        live_vis.update_geometry(live_cloud)
                        if not live_model_has_points:
                            # First time there's real geometry: point the
                            # camera at it. Before this the cloud was empty
                            # and the view had nothing to frame, so it was
                            # left pointed at an arbitrary default -- which
                            # is why the window looked blank even once
                            # points existed.
                            live_vis.reset_view_point(True)
                            live_model_has_points = True

            live_vis.poll_events()
            live_vis.update_renderer()

            tile = (427, 267)
            color_view = cv2.resize(frame.color_bgr, tile)
            depth_view = cv2.resize(depth_to_color(frame.depth_mm), tile)
            ir_view = cv2.resize(cv2.cvtColor(frame.ir_gray, cv2.COLOR_GRAY2BGR), tile)
            cv2.putText(color_view, "RGB", (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(depth_view, "Depth", (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(ir_view, "IR", (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            canvas = np.hstack([color_view, depth_view, ir_view])

            st = engine.stats
            elapsed = (now - t_scan_start) if t_scan_start else 0.0
            valid_pct = 100.0 * np.count_nonzero(frame.depth_mm) / frame.depth_mm.size
            if not warmed_up:
                remaining = max(0.0, PROJECTOR_WARMUP_SEC - (now - t_warmup_start))
                status = f"ПРОГРЕВ ПРОЕКТОРА... (глубина {valid_pct:.0f}%, нужно >30%, ~{remaining:.0f}с)"
            elif scanning and engine.is_tracking_lost:
                status = "ТРЕКИНГ ПОТЕРЯН — верни камеру в последнюю известную позицию!"
            elif scanning:
                status = "СКАНИРОВАНИЕ"
            else:
                status = "готов (нажми s для старта)"
            hud_color = (0, 0, 255) if (scanning and engine.is_tracking_lost) else (0, 255, 0)
            draw_hud(canvas, [
                f"CR-Scan Ferret — тестовый сканер  [{status}]  FPS:{fps_val:.1f}",
                f"кадров: получено {st.frames_captured}, принято {st.frames_accepted}, "
                f"отброшено {st.frames_rejected}  ключевых:{st.keyframes} петель:{st.loop_closures}  "
                f"потерь:{st.tracking_losses} релокализаций:{st.relocalizations}  t={elapsed:.0f}с",
            ], color=hud_color)

            cv2.imshow("Ferret 3D Scanner", canvas)
            key = cv2.waitKey(1) & 0xFF

            if key == ord('s'):
                if not warmed_up:
                    log.warning("Проектор ещё не прогрелся, подожди пару секунд.")
                else:
                    scanning = not scanning
                    if scanning and t_scan_start is None:
                        t_scan_start = now
                    log.info("Сканирование %s.", "ЗАПУЩЕНО" if scanning else "ПОСТАВЛЕНО НА ПАУЗУ")
            elif key == ord('f'):
                log.info("Завершаю скан по команде пользователя.")
                break
            elif key == ord('q') or key == 27:
                log.info("Выход без сохранения.")
                cam.stop()
                cv2.destroyAllWindows()
                live_vis.destroy_window()
                return
    finally:
        cam.stop()
        cv2.destroyAllWindows()
        live_vis.destroy_window()

    if engine.stats.frames_accepted == 0:
        log.warning("Ни один кадр не был захвачен — нечего сохранять.")
        return

    log.info("Захвачено %d кадров, %d ключевых кадров, %d замыканий петель (loop closures).",
             engine.stats.frames_accepted, engine.stats.keyframes, engine.stats.loop_closures)
    log.info("Дожидаюсь дозаписи кадров на диск...")
    engine.wait_for_pending_saves()
    log.info("Оптимизирую pose graph...")
    did_optimize = engine.optimize_pose_graph()
    if not did_optimize:
        log.info("Замыканий петель не было (скан короткий) — позы останутся как были.")

    log.info("Финальная пересборка модели в высоком разрешении (это не live-качество, займёт время)...")

    def progress(i, n):
        log.info("  re-fuse %d/%d", i, n)

    engine.refuse_from_disk(progress_cb=progress, resolution=engine.final_voxel_resolution)

    log.info("Строю mesh и облако точек...")
    mesh = engine.extract_mesh()
    mesh.compute_vertex_normals()
    pcd = engine.extract_point_cloud()

    mesh_path = os.path.join(scan_dir, "mesh.ply")
    cloud_path = os.path.join(scan_dir, "cloud.ply")
    o3d.io.write_triangle_mesh(mesh_path, mesh)
    o3d.io.write_point_cloud(cloud_path, pcd)
    log.info("Сохранено:")
    log.info("  mesh:  %s", mesh_path)
    log.info("  облако: %s", cloud_path)
    log.info("Mesh: %d вершин, %d треугольников", len(mesh.vertices), len(mesh.triangles))
    log.info("Облако точек: %d точек", len(pcd.points))

    log.info("Открываю окно просмотра результата (закрой его, чтобы завершить программу)...")
    if len(mesh.vertex_colors) == 0:
        mesh.paint_uniform_color([0.75, 0.75, 0.78])
    o3d.visualization.draw_geometries([mesh], window_name=f"Результат: {scan_name}",
                                       width=1280, height=800, mesh_show_back_face=True)


if __name__ == "__main__":
    main()
