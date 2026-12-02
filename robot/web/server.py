"""Rawshan web server -- stage 0: the Huayan web pendant served through us,
with one injected <script> for the Rawshan panel.

What it does:
  /ui/            -> the pendant's index.html, fetched LIVE from the
                     controller (http://<controller>/dist/), with
                     <script src="/rawshan/panel.js"> added before </body>.
  /ui/<anything>  -> passed through to http://<controller>/dist/<anything>
                     (the pendant's own JS/CSS/images, always the current
                     version from the controller -- nothing is copied).
  /rawshan/...    -> our own files (the panel), from robot/web/static/.
  anything else   -> passed through to http://<controller>/<same path>
                     (the pendant's axios baseURL is "/").
  TCP ports 7001, 9999, 9977 -> forwarded byte-for-byte to the same ports
                     on the controller. The pendant talks to its backend at
                     http://${location.hostname}:7001 / :9999 / :9977 --
                     i.e. at whatever host served the page, which is now us.

Nothing on the controller is changed; its own /dist keeps working as before.

Run (from the repo root):
    .\\.venv\\Scripts\\python.exe robot\\web\\server.py
then open http://localhost:8000/ui/ in a browser.
"""
import argparse
import asyncio
import contextlib
import json
import logging
import os
import re
import sys
import time

import httpx
import uvicorn
from fastapi import FastAPI, Request
from fastapi.responses import HTMLResponse, JSONResponse, RedirectResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # robot/ for service.py

CONTROLLER_HOST = "192.168.157.2"
FORWARD_PORTS = (7001, 9999, 9977)
HTTP_PORT = 8000
STATIC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "static")
INJECT_TAG = '<script src="/rawshan/static/panel.js" defer></script>'

# Commands the panel may send to the robot service (anything else -> 404).
ALLOWED_COMMANDS = {"connect", "disconnect", "stop", "cal_distance_start", "cal_x_start", "cal_y_start",
                    "cal_confirm", "cal_cancel", "save_calibration", "load_calibration", "hold_start", "reset_fault",
                    "corner", "corners_clear", "set_overlap", "dry_run", "scan",
                    "jog", "jog_stop", "auto_calibrate", "shift_area", "scan_resume",
                    "ql_lock", "ql_unlock", "traj_dry", "point_at", "point_miss", "aim_apply", "aim_reset", "relocalize",
                    "area_map", "area_apply", "goto_scan_end", "guard_accept",
                    "tool_teach", "tool_pick", "tool_place", "tool_continue"}
# Arguments a command may carry in its JSON body (anything else is dropped).
COMMAND_ARGS = {"corner": {"n"}, "set_overlap": {"value"}, "jog": {"dir", "speed"}, "shift_area": {"dx", "dy"},
                "traj_dry": {"run", "layer", "width", "pass_mm", "plumb"}, "point_at": {"run", "u", "v"}, "point_miss": {"x", "y"}, "relocalize": {"run", "test"}, "area_apply": {"warn"}, "area_map": {"sx", "sy"}, "goto_scan_end": {"run"},
                "tool_teach": {"slot", "which"}, "tool_pick": {"slot"}, "tool_place": {"slot"}}
JOG_DIRECTIONS = {"x+", "x-", "y+", "y-", "z+", "z-", "toward", "away", "left", "right", "up", "down"}
WALL_SCAN_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
                             "modules", "wall_scan_test")
RUNS_DIR = os.path.join(WALL_SCAN_DIR, "tests", "debug_runs")
WALLS_DIR = os.path.join(WALL_SCAN_DIR, "tests", "walls")
RUN_NAME_RE = re.compile(r"^\d{8}_\d{6}$")
FILL_LAYERS_MM = (2.0, 5.0, 10.0)
sys.path.insert(0, WALL_SCAN_DIR)  # fill_plan.py, wall_heightmap.py

# Hop-by-hop headers (RFC 7230) and ones httpx/uvicorn recompute -- never copied through.
_SKIP_HEADERS = {"connection", "keep-alive", "proxy-authenticate", "proxy-authorization", "te", "trailers",
                 "transfer-encoding", "upgrade", "content-length", "content-encoding", "host"}

log = logging.getLogger("rawshan.web")


# --- TCP port forwarding (pendant backend ports) ------------------------------

async def _pipe(reader: asyncio.StreamReader, writer: asyncio.StreamWriter):
    try:
        while True:
            data = await reader.read(65536)
            if not data:
                break
            writer.write(data)
            await writer.drain()
    except (ConnectionError, asyncio.CancelledError):
        pass
    finally:
        with contextlib.suppress(Exception):
            writer.close()


def _make_forwarder(port: int, host: str):
    async def handle(client_reader, client_writer):
        peer = client_writer.get_extra_info("peername")
        try:
            up_reader, up_writer = await asyncio.wait_for(asyncio.open_connection(host, port), timeout=5.0)
        except Exception as e:
            log.warning("port %d: cannot reach controller (%s) for %s", port, e, peer)
            client_writer.close()
            return
        await asyncio.gather(_pipe(client_reader, up_writer), _pipe(up_reader, client_writer))
    return handle


async def start_forwarders(host: str, ports) -> list:
    servers = []
    for port in ports:
        try:
            srv = await asyncio.start_server(_make_forwarder(port, host), "0.0.0.0", port)
        except OSError as e:
            log.error("port %d is busy on this computer (%s) -- the pendant will not work through /ui", port, e)
            continue
        servers.append(srv)
        log.info("forwarding :%d -> %s:%d", port, host, port)
    return servers


# --- HTTP app -----------------------------------------------------------------

def create_app(controller: str, with_robot: bool = True) -> FastAPI:
    upstream = f"http://{controller}"

    @contextlib.asynccontextmanager
    async def lifespan(app: FastAPI):
        app.state.client = httpx.AsyncClient(base_url=upstream, timeout=20.0, follow_redirects=False)
        app.state.forwarders = await start_forwarders(controller, FORWARD_PORTS)
        app.state.service = None
        if with_robot:
            from service import RawshanService  # heavy imports (camera SDK, Open3D) only when needed
            app.state.service = RawshanService(host=controller)
            app.state.service.start()
        yield
        if app.state.service is not None:
            app.state.service.shutdown()
        for srv in app.state.forwarders:
            srv.close()
        await app.state.client.aclose()

    app = FastAPI(lifespan=lifespan, docs_url=None, redoc_url=None, openapi_url=None)
    app.mount("/rawshan/static", StaticFiles(directory=STATIC_DIR), name="rawshan-static")
    os.makedirs(RUNS_DIR, exist_ok=True)
    app.mount("/rawshan/runs", StaticFiles(directory=RUNS_DIR), name="rawshan-runs")  # scan results (heightmap.png, ...)
    os.makedirs(WALLS_DIR, exist_ok=True)
    app.mount("/rawshan/walls", StaticFiles(directory=WALLS_DIR), name="rawshan-walls")  # merged walls

    # --- Rawshan API (must be registered before the catch-all pass-through) ---

    def _service(request: Request):
        return request.app.state.service

    async def _json(request: Request) -> dict:
        try:
            body = await request.json()
        except Exception:
            return {}
        return body if isinstance(body, dict) else {}

    @app.get("/rawshan/api/state")
    async def api_state(request: Request):
        svc = _service(request)
        if svc is None:
            return JSONResponse({"status": "no-robot", "instruction": "Сервер запущен без робота"})
        return JSONResponse(svc.snapshot(), headers={"Cache-Control": "no-store"})

    @app.get("/rawshan/api/runs")
    async def api_runs():
        """Recent web scans (folders with result.json), newest first."""
        runs = []
        try:
            names = sorted((d for d in os.listdir(RUNS_DIR) if os.path.isdir(os.path.join(RUNS_DIR, d))), reverse=True)
        except OSError:
            names = []
        for name in names:
            path = os.path.join(RUNS_DIR, name, "result.json")
            if not os.path.exists(path):
                continue
            try:
                with open(path, encoding="utf-8") as f:
                    runs.append(json.load(f))
            except Exception:
                continue
            if len(runs) >= 30:
                break
        return JSONResponse(runs, headers={"Cache-Control": "no-store"})

    def _lean_handeye(folder):
        """The wall's lean from the camera calibrated on the arm (to_base.wall_lean), as the panel's plumb tile."""
        try:
            sys.path.insert(0, os.path.join(os.path.dirname(WALL_SCAN_DIR), "hand_eye"))
            import to_base
            v = to_base.wall_lean(folder)
        except Exception:
            log.exception("hand-eye lean failed")
            return None
        if v is None:
            return None
        from fill_plan import load_heightmap
        _, (u0, u1, v0, v1), _ = load_heightmap(folder)
        side = "от робота" if v > 0 else "на робота"
        return dict(lean_mm_per_m=round(v, 1), lean_se_mm_per_m=0.5, span_up_mm=round(v1 - v0),
                    text=f"верх завален {side} на {abs(v):.1f} мм/м (по калибровке руки; верно, если робот стоит по уровню)")

    @app.get("/rawshan/api/fill")
    async def api_fill(run: str, layer: float = 5.0, plumb: int = 0):
        """Plaster fill plan for one scan (thickness map + volume), cached next to the scan."""
        if not RUN_NAME_RE.match(run) or not os.path.isdir(os.path.join(RUNS_DIR, run)):
            return JSONResponse({"error": "нет такого скана"}, status_code=404)
        if layer not in FILL_LAYERS_MM:
            return JSONResponse({"error": "толщина слоя: 2, 5 или 10 мм"}, status_code=400)
        from fill_plan import fill_plan_for_run
        try:
            out = await asyncio.to_thread(fill_plan_for_run, os.path.join(RUNS_DIR, run), layer, bool(plumb))
        except Exception as e:
            log.exception("fill plan failed")
            return JSONResponse({"error": str(e)}, status_code=500)
        out = dict(out, png_url=f"/rawshan/runs/{run}/{out['png']}")
        lean = _lean_handeye(os.path.join(RUNS_DIR, run))
        if lean is not None:
            out["plumb"] = lean
        else:
            try:  # wall lean from the robot poses (plumb.py); optional
                from plumb import wall_lean_for_run, describe
                lean = await asyncio.to_thread(wall_lean_for_run, os.path.join(RUNS_DIR, run))
                if lean is not None:
                    out["plumb"] = dict(lean, text=describe(lean))
            except Exception:
                log.exception("plumb failed")
        return JSONResponse(out, headers={"Cache-Control": "no-store"})

    # --- walls: several scans merged into one (modules/wall_scan_test/wall_project.py) ---
    wall_lock = asyncio.Lock()   # one merge at a time (CPU + files)

    def _wall_error(e: Exception):
        return JSONResponse({"error": str(e)}, status_code=400)

    @app.get("/rawshan/api/walls")
    async def api_walls():
        import wall_project as WP
        return JSONResponse(await asyncio.to_thread(WP.list_walls), headers={"Cache-Control": "no-store"})

    @app.post("/rawshan/api/walls")
    async def api_wall_create(request: Request):
        import wall_project as WP
        body = await _json(request)
        return JSONResponse(WP.create_wall(str(body.get("name", ""))))

    @app.get("/rawshan/api/walls/{wid}")
    async def api_wall_get(wid: str):
        import wall_project as WP
        try:
            return JSONResponse(WP.summary(WP.load_wall(wid)) | {"joint": WP.load_wall(wid).get("joint")},
                                headers={"Cache-Control": "no-store"})
        except Exception as e:
            return _wall_error(e)

    @app.post("/rawshan/api/walls/{wid}/add")
    async def api_wall_add(wid: str, request: Request):
        import wall_project as WP
        body = await _json(request)
        run = str(body.get("run", ""))
        if not RUN_NAME_RE.match(run):
            return _wall_error(ValueError("нет такого скана"))
        if wall_lock.locked():
            return _wall_error(RuntimeError("идёт склейка другого участка -- подождите"))
        async with wall_lock:
            try:
                out = await asyncio.to_thread(WP.add_patch, wid, run, bool(body.get("moved", False)),
                                              int(body.get("neighbor", -1)), str(body.get("dir", "right")))
            except ValueError as e:   # expected refusals ("already in the wall", ...)
                return _wall_error(e)
            except Exception as e:
                log.exception("wall add failed")
                return _wall_error(e)
        return JSONResponse(out)

    @app.post("/rawshan/api/walls/{wid}/remove")
    async def api_wall_remove(wid: str, request: Request):
        import wall_project as WP
        body = await _json(request)
        if wall_lock.locked():
            return _wall_error(RuntimeError("идёт склейка -- подождите"))
        async with wall_lock:
            try:
                out = await asyncio.to_thread(WP.remove_patch, wid, int(body.get("index", -1)))
            except Exception as e:
                return _wall_error(e)
        return JSONResponse(out)

    @app.get("/rawshan/api/walls/{wid}/fill")
    async def api_wall_fill(wid: str, layer: float = 5.0, plumb: int = 0):
        import wall_project as WP
        from fill_plan import fill_plan_for_run
        if layer not in FILL_LAYERS_MM:
            return _wall_error(ValueError("толщина слоя: 2, 5 или 10 мм"))
        try:
            d = WP._wall_dir(wid)
            out = await asyncio.to_thread(fill_plan_for_run, d, layer, bool(plumb))
        except Exception as e:
            return _wall_error(e)
        out = dict(out, png_url=f"/rawshan/walls/{wid}/{out['png']}")
        lean = _lean_handeye(d)
        if lean is not None:
            out["plumb"] = lean
        return JSONResponse(out, headers={"Cache-Control": "no-store"})

    @app.get("/rawshan/api/mapview")
    async def api_mapview(run: str, mode: str = "shape"):
        """The map without axes (pixel = cell) to click a point on -- path_follow.save_map_view()."""
        if not RUN_NAME_RE.match(run):
            return JSONResponse({"error": "нет такого скана"}, status_code=404)
        if os.path.isdir(os.path.join(RUNS_DIR, run)):
            d, base = os.path.join(RUNS_DIR, run), f"/rawshan/runs/{run}/"
        elif os.path.isdir(os.path.join(WALLS_DIR, run)):
            d, base = os.path.join(WALLS_DIR, run), f"/rawshan/walls/{run}/"
        else:
            return JSONResponse({"error": "нет такого скана"}, status_code=404)
        if mode not in ("shape", "detail"):
            return JSONResponse({"error": "mode: shape | detail"}, status_code=400)
        import path_follow as PF
        try:
            out = await asyncio.to_thread(PF.save_map_view, d, mode)
        except Exception as e:
            log.exception("map view failed")
            return JSONResponse({"error": str(e)}, status_code=500)
        return JSONResponse(dict(out, png_url=f"{base}{out['png']}?v={int(time.time())}"),
                            headers={"Cache-Control": "no-store"})

    @app.get("/rawshan/api/trajectory")
    async def api_trajectory(run: str = "", wall: str = "", layer: float = 5.0, width: float = 60.0, pass_mm: float = 10.0,
                             plumb: int = 0):
        """Application path from the fill plan (trajectory.py) of a scan or a wall; cached next to it."""
        import trajectory as TR
        if layer not in FILL_LAYERS_MM:
            return JSONResponse({"error": "толщина слоя: 2, 5 или 10 мм"}, status_code=400)
        if width not in TR.WIDTHS_MM or pass_mm not in TR.PASSES_MM:
            return JSONResponse({"error": "полоса 40/60/100 мм, проход 5/10/20 мм"}, status_code=400)
        if wall:
            import wall_project as WP
            try:
                d = WP._wall_dir(wall)
            except Exception as e:
                return _wall_error(e)
            base = f"/rawshan/walls/{wall}/"
        else:
            if not RUN_NAME_RE.match(run) or not os.path.isdir(os.path.join(RUNS_DIR, run)):
                return JSONResponse({"error": "нет такого скана"}, status_code=404)
            d = os.path.join(RUNS_DIR, run)
            base = f"/rawshan/runs/{run}/"
        try:
            out = await asyncio.to_thread(TR.trajectory_for_run, d, layer, width, pass_mm, TR.DEFAULT_SPEED_MM_S, bool(plumb))
        except Exception as e:
            log.exception("trajectory failed")
            return JSONResponse({"error": str(e)}, status_code=500)
        return JSONResponse(dict(out, png_url=base + out["png"], json_url=base + out["json"]),
                            headers={"Cache-Control": "no-store"})

    @app.get("/rawshan/api/surface")
    async def api_surface(run: str = "", wall: str = "", layer: float = 5.0):
        """Thinned heightmap + fill plan + small-detail map of a scan or a wall for the 3D view."""
        from surface3d import surface_for_folder
        if layer not in FILL_LAYERS_MM:
            return JSONResponse({"error": "толщина слоя: 2, 5 или 10 мм"}, status_code=400)
        if run:
            if not RUN_NAME_RE.match(run) or not os.path.isdir(os.path.join(RUNS_DIR, run)):
                return JSONResponse({"error": "нет такого скана"}, status_code=404)
            folder = os.path.join(RUNS_DIR, run)
        elif wall:
            import wall_project as WP
            try:
                folder = WP._wall_dir(wall)
            except ValueError as e:
                return JSONResponse({"error": str(e)}, status_code=400)
        else:
            return JSONResponse({"error": "укажите run или wall"}, status_code=400)
        try:
            out = await asyncio.to_thread(surface_for_folder, folder, layer)
        except Exception as e:
            log.exception("surface failed")
            return JSONResponse({"error": str(e)}, status_code=400)
        return JSONResponse(out, headers={"Cache-Control": "no-store"})

    @app.get("/rawshan/api/relief")
    async def api_relief(run: str = "", wall: str = ""):
        """Small-detail map (big shape removed) of a scan or a wall; cached as relief.png."""
        from relief import save_relief_png
        if run:
            if not RUN_NAME_RE.match(run) or not os.path.isdir(os.path.join(RUNS_DIR, run)):
                return JSONResponse({"error": "нет такого скана"}, status_code=404)
            folder, base = os.path.join(RUNS_DIR, run), f"/rawshan/runs/{run}/"
        elif wall:
            import wall_project as WP
            try:
                folder, base = WP._wall_dir(wall), f"/rawshan/walls/{wall}/"
            except ValueError as e:
                return JSONResponse({"error": str(e)}, status_code=400)
        else:
            return JSONResponse({"error": "укажите run или wall"}, status_code=400)
        png = os.path.join(folder, "relief.png")
        hm = os.path.join(folder, "heightmap.npz")
        try:
            if not os.path.isfile(png) or (os.path.isfile(hm) and os.path.getmtime(hm) > os.path.getmtime(png)):
                info = await asyncio.to_thread(save_relief_png, folder)
            else:
                info = {"png": "relief.png"}
        except Exception as e:
            log.exception("relief failed")
            return JSONResponse({"error": str(e)}, status_code=400)
        return JSONResponse(dict(info, png_url=base + "relief.png", v=int(os.path.getmtime(png))),
                            headers={"Cache-Control": "no-store"})

    @app.get("/rawshan/api/report")
    async def api_report(run: str = "", wall: str = "", layer: float = 5.0):
        """One-page PDF of a scan (?run=) or a wall (?wall=), same numbers as the page."""
        from fastapi.responses import FileResponse
        from report import build_report
        if layer not in FILL_LAYERS_MM:
            return JSONResponse({"error": "толщина слоя: 2, 5 или 10 мм"}, status_code=400)
        try:
            if run:
                if not RUN_NAME_RE.match(run) or not os.path.isdir(os.path.join(RUNS_DIR, run)):
                    return JSONResponse({"error": "нет такого скана"}, status_code=404)
                folder = os.path.join(RUNS_DIR, run)
                plumb = None
                try:
                    from plumb import wall_lean_for_run, describe
                    lean = wall_lean_for_run(folder)
                    plumb = dict(lean, text=describe(lean)) if lean else None
                except Exception:
                    pass
                title = f"Скан {run[6:8]}.{run[4:6]}.{run[:4]} {run[9:11]}:{run[11:13]}"
                path = await asyncio.to_thread(build_report, folder, title, "Rawshan · скан стены", layer, plumb)
                name = f"rawshan_{run}.pdf"
            elif wall:
                import wall_project as WP
                w = WP.load_wall(wall)
                folder = WP._wall_dir(wall)
                sub = f"Стена из {len(w['patches'])} сканов · станций {w.get('stations', 1)}"
                path = await asyncio.to_thread(build_report, folder, w["name"], sub, layer, None)
                name = f"rawshan_wall_{wall}.pdf"
            else:
                return JSONResponse({"error": "укажите run или wall"}, status_code=400)
        except ValueError as e:
            return JSONResponse({"error": str(e)}, status_code=400)
        except Exception as e:
            log.exception("report failed")
            return JSONResponse({"error": str(e)}, status_code=400)
        return FileResponse(path, media_type="application/pdf", filename=name)

    @app.post("/rawshan/api/heartbeat")
    async def api_heartbeat(request: Request):
        svc = _service(request)
        if svc is not None:
            svc.heartbeat()
        return {"ok": True}

    @app.post("/rawshan/api/cmd/{name}")
    async def api_cmd(name: str, request: Request):
        svc = _service(request)
        if name not in ALLOWED_COMMANDS:
            return JSONResponse({"ok": False, "error": f"unknown command {name}"}, status_code=404)
        if svc is None:
            return JSONResponse({"ok": False, "error": "no robot service"}, status_code=503)
        args = {}
        if name in COMMAND_ARGS:
            try:
                body = await request.json()
            except Exception:
                body = {}
            if isinstance(body, dict):
                for k, v in body.items():
                    if k not in COMMAND_ARGS[name]:
                        continue
                    if k == "dir":
                        if v in JOG_DIRECTIONS:
                            args[k] = v
                    elif k == "run":            # a scan folder name, nothing else (no paths)
                        if isinstance(v, str) and RUN_NAME_RE.match(v):
                            args[k] = v
                    elif isinstance(v, (int, float)) and not isinstance(v, bool):
                        args[k] = v
        svc.heartbeat()
        svc.command(name, **args)
        return {"ok": True}

    @app.get("/rawshan/api/stream.mjpg")
    async def api_stream(request: Request):
        svc = _service(request)

        async def frames():
            boundary = b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"
            last = None
            while not await request.is_disconnected():
                jpg = svc.preview_jpeg() if svc is not None else None
                if jpg is not None and jpg is not last:
                    last = jpg
                    yield boundary + jpg + b"\r\n"
                await asyncio.sleep(0.08)

        return StreamingResponse(frames(), media_type="multipart/x-mixed-replace; boundary=frame",
                                 headers={"Cache-Control": "no-store"})

    async def proxy(request: Request, upstream_path: str) -> Response:
        client: httpx.AsyncClient = request.app.state.client
        headers = {k: v for k, v in request.headers.items() if k.lower() not in _SKIP_HEADERS}
        try:
            r = await client.request(request.method, upstream_path, params=request.query_params,
                                     headers=headers, content=await request.body())
        except httpx.HTTPError as e:
            return Response(f"Rawshan: controller {controller} not reachable ({e.__class__.__name__})",
                            status_code=502, media_type="text/plain; charset=utf-8")
        out_headers = {k: v for k, v in r.headers.items() if k.lower() not in _SKIP_HEADERS}
        return Response(content=r.content, status_code=r.status_code, headers=out_headers)

    @app.get("/ui")
    async def ui_redirect():
        return RedirectResponse("/ui/")

    @app.get("/ui/")
    @app.get("/ui/index.html")
    async def ui_index(request: Request):
        try:
            r = await request.app.state.client.get("/dist/")
        except httpx.HTTPError as e:
            return HTMLResponse(f"<h3>Rawshan: контроллер {controller} недоступен ({e.__class__.__name__})</h3>",
                                status_code=502)
        html = r.text
        if INJECT_TAG not in html:
            html = html.replace("</body>", INJECT_TAG + "\n</body>", 1) if "</body>" in html else html + INJECT_TAG
        return HTMLResponse(html, status_code=r.status_code, headers={"Cache-Control": "no-store"})

    @app.api_route("/ui/{path:path}", methods=["GET", "HEAD"])
    async def ui_assets(path: str, request: Request):
        return await proxy(request, f"/dist/{path}")

    @app.api_route("/{path:path}", methods=["GET", "POST", "PUT", "PATCH", "DELETE", "OPTIONS", "HEAD"])
    async def passthrough(path: str, request: Request):
        return await proxy(request, f"/{path}")

    return app


def main():
    ap = argparse.ArgumentParser(description="Rawshan web: Huayan pendant + Rawshan panel")
    ap.add_argument("--controller", default=CONTROLLER_HOST)
    ap.add_argument("--port", type=int, default=HTTP_PORT)
    ap.add_argument("--no-robot", action="store_true", help="только пульт через /ui, без сервиса робота и камеры")
    args = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
                        datefmt="%H:%M:%S")
    print(f"Rawshan web: open http://localhost:{args.port}/ui/  (controller {args.controller})")
    uvicorn.run(create_app(args.controller, with_robot=not args.no_robot), host="0.0.0.0", port=args.port,
                log_level="warning")


if __name__ == "__main__":
    main()
