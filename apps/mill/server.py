
"""Сервер фрезеровщика: страница + API. Только рука, без камеры и станции.
Запуск из корня репо:  .\\.venv\\Scripts\\python.exe apps\\mill\\server.py   ->  http://localhost:8100/mill/"""
import asyncio
import logging
import os
import sys
 
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)
 
import uvicorn  # noqa: E402
from fastapi import FastAPI, Request  # noqa: E402
from fastapi.responses import FileResponse, JSONResponse, RedirectResponse  # noqa: E402
from fastapi.staticfiles import StaticFiles  # noqa: E402
 
from apps.mill.service import JOG_DIRS, SERVICE_COMMANDS, MillService  # noqa: E402
from rawshan.processes.milling import programs as P  # noqa: E402
from rawshan.processes.milling.machine import COMMANDS  # noqa: E402
 
STATIC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "static")
SHARED = os.path.join(ROOT, "apps", "web", "static")       # gcode3d.js и three.js -- общие с панелью Rawshan
PORT = 8100
NAME_ARGS = {"program", "ucs"}                 # текстовые аргументы: имя, не путь
ALL_COMMANDS = {**COMMANDS, **SERVICE_COMMANDS}
NO_STORE = {"Cache-Control": "no-store"}
log = logging.getLogger("rawshan.mill.web")
 
 
async def _json(request):
    try:
        body = await request.json()
    except Exception:
        return {}
    return body if isinstance(body, dict) else {}
 
 
def command_args(name, body):
    """Только аргументы из COMMANDS: числа и короткие имена без путей."""
    args = {}
    if not isinstance(body, dict):
        return args
    for k, v in body.items():
        if k not in ALL_COMMANDS.get(name, set()):
            continue
        if k == "dir":
            if v in JOG_DIRS:
                args[k] = v
        elif k in NAME_ARGS:
            if isinstance(v, str) and len(v) <= 120 and not any(c in v for c in "/\\\0"):
                args[k] = v.strip()
        elif isinstance(v, (int, float)) and not isinstance(v, bool):
            args[k] = v
    return args
 
 
def create_app(service=None):
    app = FastAPI(title="Rawshan -- фрезеровщик")
    app.state.svc = service or MillService()
    os.makedirs(STATIC, exist_ok=True)
    app.mount("/mill/static", StaticFiles(directory=STATIC), name="mill-static")
    app.mount("/mill/shared", StaticFiles(directory=SHARED), name="mill-shared")
 
    def _err(e, code=400):
        return JSONResponse({"error": str(e)}, status_code=code)
 
    @app.get("/")
    async def root():
        return RedirectResponse("/mill/")
 
    @app.get("/mill/")
    async def page():
        return FileResponse(os.path.join(STATIC, "index.html"), headers={"Cache-Control": "no-cache"})
 
    # --- состояние и команды -----------------------------------------------------
    @app.get("/mill/api/state")
    async def state(request: Request):
        return JSONResponse(request.app.state.svc.snapshot(), headers=NO_STORE)
 
    @app.post("/mill/api/heartbeat")
    async def heartbeat(request: Request):
        request.app.state.svc.heartbeat()
        return {"ok": True}
 
    @app.post("/mill/api/cmd/{name}")
    async def cmd(name: str, request: Request):
        if name not in ALL_COMMANDS:
            return JSONResponse({"ok": False, "error": f"unknown command {name}"}, status_code=404)
        body = await _json(request)
        svc = request.app.state.svc
        svc.heartbeat()
        svc.command(name, **command_args(name, body))
        return {"ok": True}
 
    # --- программы G-code (без робота) -----------------------------------------
    @app.get("/mill/api/programs")
    async def api_programs():
        return JSONResponse(await asyncio.to_thread(P.listing), headers=NO_STORE)
 
    @app.post("/mill/api/program")
    async def api_program_upload(request: Request):
        """{name, text}: сохранить программу и вернуть её просмотр."""
        body = await _json(request)
        name, text = body.get("name"), body.get("text")
        if not isinstance(text, str):
            return _err("нет текста программы")
        try:
            name = await asyncio.to_thread(P.save, name, text)
            out = await asyncio.to_thread(P.preview, name, text)
        except P.ProgramError as e:
            return _err(e)
        except Exception as e:
            log.exception("G-code upload failed")
            return _err(e, 500)
        return JSONResponse(out, headers=NO_STORE)
 
    @app.get("/mill/api/program")
    async def api_program(name: str):
        try:
            out = await asyncio.to_thread(P.preview, name)
        except P.ProgramError as e:
            return _err(e, 404)
        except Exception as e:
            log.exception("G-code preview failed")
            return _err(e, 500)
        return JSONResponse(out, headers=NO_STORE)
 
    return app
 
 
if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
                        datefmt="%H:%M:%S")
    print(f"Фрезеровщик: http://localhost:{PORT}/mill/  (старый сервер Rawshan закройте)")
    uvicorn.run(create_app(), host="0.0.0.0", port=PORT)