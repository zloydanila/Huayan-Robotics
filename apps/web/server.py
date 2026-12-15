"""Rawshan web server -- stage 0: the Huayan web pendant served through us,
with one injected <script> for the Rawshan panel.

What it does:
  /ui/            -> the pendant's index.html, fetched LIVE from the
                     controller (http://<controller>/dist/), with
                     <script src="/rawshan/panel.js"> added before </body>.
  /ui/<anything>  -> passed through to http://<controller>/dist/<anything>
                     (the pendant's own JS/CSS/images, always the current
                     version from the controller -- nothing is copied).
  /rawshan/...    -> our own files (the panel), from apps/web/static/.
  anything else   -> passed through to http://<controller>/<same path>
                     (the pendant's axios baseURL is "/").
  TCP ports 7001, 9999, 9977 -> forwarded byte-for-byte to the same ports
                     on the controller. The pendant talks to its backend at
                     http://${location.hostname}:7001 / :9999 / :9977 --
                     i.e. at whatever host served the page, which is now us.

Nothing on the controller is changed; its own /dist keeps working as before.

Run (from the repo root):
    .\\.venv\\Scripts\\python.exe apps\\web\\server.py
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

SIM_SCENES = ("wall", "box", "hood", "step", "panel")      # = rawshan.station.sim.SCENES (tests/test_sim.py checks)


def _sim_from_argv(argv) -> str:
    """--sim [scene] read BEFORE the package is imported: rawshan.core.paths picks data/sim/ from RAWSHAN_SIM."""
    for i, a in enumerate(argv):
        if a == "--sim":
            nxt = argv[i + 1] if i + 1 < len(argv) else ""
            return nxt if nxt and not nxt.startswith("-") else "wall"
        if a.startswith("--sim="):
            return a.split("=", 1)[1] or "wall"
    return ""


if __name__ == "__main__" and _sim_from_argv(sys.argv[1:]):
    os.environ["RAWSHAN_SIM"] = _sim_from_argv(sys.argv[1:])

from rawshan.core import paths as _paths  # noqa: E402
from rawshan.processes import registry as _processes  # noqa: E402  (light: no camera / arm SDK)

CONTROLLER_HOST = "192.168.157.2"
FORWARD_PORTS = (7001, 9999, 9977)
HTTP_PORT = 8000
STATIC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "static")
INJECT_TAG = '<script src="/rawshan/static/panel.js" defer></script>'


def inject_tag() -> str:
    """The panel's script tag with the file's version (mtime): a new panel.js after `git pull` is fetched at
    once instead of the browser's cached one (2026-12-02: Edge kept the old panel even after Ctrl+F5)."""
    try:
        v = int(os.path.getmtime(os.path.join(STATIC_DIR, "panel.js")))
    except OSError:
        v = 0
    return f'<script src="/rawshan/static/panel.js?v={v}" defer></script>'


class _RevalidatedStatic(StaticFiles):
    """Our own files (panel, 3D views): the browser must ask every time (a cheap 304 if unchanged)."""

    async def get_response(self, path, scope):
        resp = await super().get_response(path, scope)
        resp.headers["Cache-Control"] = "no-cache"
        return resp

# Commands the panel may send to the robot service (anything else -> 404): the station's own ...
STATION_COMMANDS = {"connect", "disconnect", "stop", "cal_distance_start", "cal_x_start", "cal_y_start",
                    "cal_confirm", "cal_cancel", "save_calibration", "load_calibration", "hold_start", "reset_fault",
                    "corner", "corners_clear", "set_overlap", "dry_run", "scan",
                    "jog", "jog_stop", "auto_calibrate", "shift_area", "scan_resume",
                    "ql_lock", "ql_unlock", "point_at", "point_miss", "aim_apply", "aim_reset", "relocalize",
                    "area_map", "area_apply", "goto_scan_end", "guard_accept",
                    "tool_teach", "tool_pick", "tool_place", "tool_continue", "select_process",
                    "object_table", "object_scan", "demo_point", "demo_go", "demo_start", "demo_stop"}
# ... and every process's (rawshan/processes/registry.py: Process.commands)
ALLOWED_COMMANDS = STATION_COMMANDS | set(_processes.commands())
# Arguments a command may carry in its JSON body (anything else is dropped).
COMMAND_ARGS = {"corner": {"n"}, "set_overlap": {"value"}, "jog": {"dir", "speed"}, "shift_area": {"dx", "dy"},
                "point_at": {"run", "u", "v"}, "point_miss": {"x", "y"}, "relocalize": {"run", "test"}, "area_apply": {"warn"}, "area_map": {"sx", "sy"}, "goto_scan_end": {"run"},
                "tool_teach": {"slot", "which"}, "tool_pick": {"slot"}, "tool_place": {"slot"},
                "select_process": {"process"},
                "demo_point": {"n"}, "demo_go": {"n"}, "demo_start": {"cycles", "speed", "acc"},
                **_processes.commands()}
JOG_DIRECTIONS = {"x+", "x-", "y+", "y-", "z+", "z-", "toward", "away", "left", "right", "up", "down"}
RUNS_DIR = _paths.RUNS_DIR
WALLS_DIR = _paths.WALLS_DIR
RUN_NAME_RE = _paths.RUN_NAME_RE

# Names a process keeps itself (a G-code file, a saved UCS): a plain short name, never a path.
_NAME_ARGS = {"program", "ucs"}


def command_args(name: str, body) -> dict:
    """The arguments of a command from its JSON body: only the ones COMMAND_ARGS lists, each checked."""
    args = {}
    if name not in COMMAND_ARGS or not isinstance(body, dict):
        return args
    for k, v in body.items():
        if k not in COMMAND_ARGS[name]:
            continue
        if k == "dir":
            if v in JOG_DIRECTIONS:
                args[k] = v
        elif k == "run":            # a scan folder name, nothing else (no paths)
            if isinstance(v, str) and RUN_NAME_RE.match(v):
                args[k] = v
        elif k == "process":        # a process id from the registry, nothing else
            if v in _processes.names():
                args[k] = v
        elif k in _NAME_ARGS:       # the process checks the name itself; here only: short, no path
            if isinstance(v, str) and len(v) <= 120 and not any(c in v for c in "/\\\0") and v.strip() not in (".", ".."):
                args[k] = v.strip()
        elif isinstance(v, (int, float)) and not isinstance(v, bool):
            args[k] = v
    return args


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

def create_app(controller: str, with_robot: bool = True, sim: str = "", only_process=None) -> FastAPI:
    """sim: a scene of the station SIMULATION (rawshan/station/sim) -- no controller, no robot, no camera:
    /ui/ is our own page with the panel, the pendant's passthrough is off."""
    if only_process not in (None, "paint", "plaster"):
        raise ValueError("Неизвестный профиль станции")
    upstream = f"http://{controller}"

    @contextlib.asynccontextmanager
    async def lifespan(app: FastAPI):
        app.state.client = httpx.AsyncClient(base_url=upstream, timeout=20.0, follow_redirects=False)
        app.state.forwarders = [] if sim or only_process else await start_forwarders(controller, FORWARD_PORTS)
        app.state.service = None
        if with_robot:
            from rawshan.station.service import RawshanService  # heavy imports (camera SDK, Open3D) only when needed
            app.state.service = RawshanService(host=controller, sim=sim or None, only_process=only_process)
            app.state.service.start()
        yield
        if app.state.service is not None:
            app.state.service.shutdown()
        for srv in app.state.forwarders:
            srv.close()
        await app.state.client.aclose()

    app = FastAPI(lifespan=lifespan, docs_url=None, redoc_url=None, openapi_url=None)
    app.mount("/rawshan/static", _RevalidatedStatic(directory=STATIC_DIR), name="rawshan-static")
    os.makedirs(RUNS_DIR, exist_ok=True)
    app.mount("/rawshan/runs", StaticFiles(directory=RUNS_DIR), name="rawshan-runs")  # scan results (heightmap.png, ...)
    os.makedirs(WALLS_DIR, exist_ok=True)
    app.mount("/rawshan/walls", StaticFiles(directory=WALLS_DIR), name="rawshan-walls")  # merged walls
    os.makedirs(_paths.OBJECTS_DIR, exist_ok=True)
    app.mount("/rawshan/objects", StaticFiles(directory=_paths.OBJECTS_DIR), name="rawshan-objects")  # object scans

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

    @app.get("/rawshan/api/trace.zip")
    async def api_trace(request: Request):
        svc = _service(request)
        if svc is None:
            return Response(status_code=503)
        content = await asyncio.to_thread(svc.journal.export)
        return Response(content, media_type="application/zip", headers={
            "Cache-Control": "no-store", "Content-Disposition": 'attachment; filename="station.zip"'})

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

    # the processes' own pages of the API (results of plastering: fill plan, walls, trajectory, report ...)
    from apps.web.routes import plaster as _plaster_routes
    if only_process != "paint":
        _plaster_routes.register(app, _json)
    from apps.web.routes import milling as _milling_routes
    if only_process is None:
        _milling_routes.register(app, _json)
    if sim:
        from apps.web.routes import paint_sim, plaster_sim
        for page in ("paint", "plaster"):
            folder = os.path.join(os.path.dirname(STATIC_DIR), page)
            app.mount(f"/rawshan/{page}", _RevalidatedStatic(directory=folder, html=True), name=f"{page}-preview")
        paint_sim.register(app)
        plaster_sim.register(app)

    @app.get("/rawshan/api/objects")
    async def api_objects():
        """Scans of objects (car parts), newest first (rawshan/scan/object/store.py)."""
        from rawshan.scan.object.store import list_scans
        return JSONResponse(await asyncio.to_thread(list_scans), headers={"Cache-Control": "no-store"})

    @app.get("/rawshan/api/mapview")
    async def api_mapview(run: str, mode: str = "shape"):
        """The map without axes (pixel = cell) to click a point on -- scan/map_view.save_map_view()."""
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
        from rawshan.scan.map_view import save_map_view
        try:
            out = await asyncio.to_thread(save_map_view, d, mode)
        except Exception as e:
            log.exception("map view failed")
            return JSONResponse({"error": str(e)}, status_code=500)
        return JSONResponse(dict(out, png_url=f"{base}{out['png']}?v={int(time.time())}"),
                            headers={"Cache-Control": "no-store"})

    @app.get("/rawshan/api/relief")
    async def api_relief(run: str = "", wall: str = ""):
        """Small-detail map (big shape removed) of a scan or a wall; cached as relief.png."""
        from rawshan.scan.relief import save_relief_png
        if run:
            if not RUN_NAME_RE.match(run) or not os.path.isdir(os.path.join(RUNS_DIR, run)):
                return JSONResponse({"error": "нет такого скана"}, status_code=404)
            folder, base = os.path.join(RUNS_DIR, run), f"/rawshan/runs/{run}/"
        elif wall:
            folder, base = os.path.join(WALLS_DIR, wall), f"/rawshan/walls/{wall}/"
            if not RUN_NAME_RE.match(wall) or not os.path.isdir(folder):
                return JSONResponse({"error": "нет такой стены"}, status_code=400)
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

    @app.post("/rawshan/api/heartbeat")
    async def api_heartbeat(request: Request):
        svc = _service(request)
        if svc is not None:
            svc.heartbeat()
        return {"ok": True}

    @app.post("/rawshan/api/cmd/{name}")
    async def api_cmd(name: str, request: Request):
        svc = _service(request)
        owner = _processes.owner(name)
        if only_process and (name == "select_process" or (owner and owner.name != only_process)):
            return JSONResponse({"ok": False, "error": "Другой процесс"}, status_code=404)
        if name not in ALLOWED_COMMANDS:
            return JSONResponse({"ok": False, "error": f"unknown command {name}"}, status_code=404)
        if svc is None:
            return JSONResponse({"ok": False, "error": "no robot service"}, status_code=503)
        body = {}
        if name in COMMAND_ARGS:
            try:
                body = await request.json()
            except Exception:
                body = {}
        args = command_args(name, body)
        svc.heartbeat()
        if name == "stop":
            svc.stop_now()            # the arm stops now, not after the service thread's current work
        else:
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
        if sim or only_process:  # Never forward missing simulation assets or unknown API paths to the controller.
            return Response(status_code=404)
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
        if only_process:
            title = {"paint": "Покраска деталей", "plaster": "Штукатурка"}[only_process]
            mode = "Симуляция" if sim else "Оборудование"
            html = (f'<!doctype html><html lang="ru"><meta charset="utf-8"><title>{title} · {mode}</title>'
                    '<style>body{margin:0;background:#202632}#rs-close,[data-tab="demo"]{display:none!important}</style>'
                    f'<body data-station="{mode}">{inject_tag()}</body></html>')
            return HTMLResponse(html, headers={"Cache-Control": "no-store"})
        if sim:
            return HTMLResponse(sim_page(sim), headers={"Cache-Control": "no-store"})
        try:
            r = await request.app.state.client.get("/dist/")
        except httpx.HTTPError as e:
            return HTMLResponse(f"<h3>Rawshan: контроллер {controller} недоступен ({e.__class__.__name__})</h3>",
                                status_code=502)
        html = r.text
        if "/rawshan/static/panel.js" not in html:
            tag = inject_tag()
            html = html.replace("</body>", tag + "\n</body>", 1) if "</body>" in html else html + tag
        return HTMLResponse(html, status_code=r.status_code, headers={"Cache-Control": "no-store"})

    @app.api_route("/ui/{path:path}", methods=["GET", "HEAD"])
    async def ui_assets(path: str, request: Request):
        return await proxy(request, f"/dist/{path}")

    @app.api_route("/{path:path}", methods=["GET", "POST", "PUT", "PATCH", "DELETE", "OPTIONS", "HEAD"])
    async def passthrough(path: str, request: Request):
        return await proxy(request, f"/{path}")

    return app


SIM_PAGE = """<!DOCTYPE html>
<html lang="ru"><head><meta charset="utf-8"><title>Rawshan -- симуляция</title>
<style>
  body { margin: 0; background: #1b1e24; color: #ddd; font-family: sans-serif; }
  .nav-wrap { display: flex; gap: 6px; padding: 6px 10px; background: #23272f; border-bottom: 2px solid #e0a030; }
  .nav-wrap .row { display: flex; gap: 6px; align-items: center; }
  .nav-wrap .tile { padding: 8px 14px; background: #2d323c; border-radius: 4px; cursor: default; }
  .sim-badge { margin-left: auto; color: #e0a030; font-weight: bold; align-self: center; }
</style></head>
<body>
<div class="nav-wrap"><div class="row">
  <div class="tile"><span>Готовность</span></div>
  <div class="tile"><span>HRApp</span></div>
  <div class="tile"><span>Движение</span></div>
  <a class="tile" href="/rawshan/paint/?scene=__SCENE__" style="color:#67e0ce">Покраска 3D</a>
  <a class="tile" href="/rawshan/plaster/" style="color:#67e0ce">Штукатурка</a>
</div><div class="sim-badge">СИМУЛЯЦИЯ: сцена «__SCENE__», робота и камеры нет</div></div>
__PANEL__
</body></html>
"""


def sim_page(scene: str) -> str:
    """/ui/ of the simulation: no pendant -- a stand-in tile row the panel puts its tile into."""
    return SIM_PAGE.replace("__SCENE__", scene).replace("__PANEL__", inject_tag())


def main():
    ap = argparse.ArgumentParser(description="Rawshan web: Huayan pendant + Rawshan panel")
    ap.add_argument("--controller", default=CONTROLLER_HOST)
    ap.add_argument("--port", type=int, default=HTTP_PORT)
    ap.add_argument("--no-robot", action="store_true", help="только пульт через /ui, без сервиса робота и камеры")
    ap.add_argument("--sim", nargs="?", const="wall", default="", metavar="СЦЕНА",
                    help="симуляция станции без робота и камеры: wall (стена, по умолчанию) | box | hood | step | panel "
                         "(деталь на столе). Данные и калибровки -- в data/sim/")
    args = ap.parse_args()
    if args.sim:
        if args.sim not in SIM_SCENES:
            ap.error(f"сцена {args.sim!r}: одна из {', '.join(SIM_SCENES)}")
        if _paths.SIM != args.sim:              # set at the top of this file, before the package was imported
            ap.error("--sim: сцена не дошла до rawshan.core.paths -- запускайте apps/web/server.py напрямую")
    logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
                        datefmt="%H:%M:%S")
    if not args.sim:
        from rawshan.core.migrate import migrate_old_layout
        migrate_old_layout()    # this computer's scans/calibrations from modules/... -> data/, calib/ (once)
    print(f"Rawshan web: open http://localhost:{args.port}/ui/  " +
          (f"(СИМУЛЯЦИЯ, сцена {args.sim})" if args.sim else f"(controller {args.controller})"))
    uvicorn.run(create_app(args.controller, with_robot=not args.no_robot, sim=args.sim), host="0.0.0.0",
                port=args.port,
                log_level="warning")


if __name__ == "__main__":
    main()
