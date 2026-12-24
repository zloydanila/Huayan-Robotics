
"""Сервер фрезеровщика: родной пульт контроллера с плиткой «Milling» + API. Камера по запросу, без станции.
Запуск из корня репо:  .\\.venv\\Scripts\\python.exe apps\\mill\\server.py
  http://localhost:8100/ui/    -> пульт контроллера (Готовность, Управление, Программа, Движение) + плитка Milling
  http://localhost:8100/mill/  -> только страница фрезеровщика
Пульту нужны порты контроллера 7001/9999/9977 -- общий сервер (apps/web/server.py) в это время не запускать."""
import asyncio
import base64
import contextlib
import hashlib
import logging
import os
import sys
 
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

if __name__ == "__main__" and "--offline" in sys.argv[1:]:
    os.environ["RAWSHAN_SIM"] = "mill"  # isolate files before importing rawshan.core.paths
 
import uvicorn  # noqa: E402
from fastapi import FastAPI, Request  # noqa: E402
import httpx  # noqa: E402
from fastapi.responses import FileResponse, HTMLResponse, JSONResponse, RedirectResponse, Response  # noqa: E402
from fastapi.staticfiles import StaticFiles  # noqa: E402
 
from apps.web.server import _SKIP_HEADERS, CONTROLLER_HOST, _RevalidatedStatic, FORWARD_PORTS, start_forwarders  # noqa: E402
from apps.mill import calibration  # noqa: E402
from apps.mill.service import JOG_DIRS, JOG_SPEED, JOG_STEP, SERVICE_COMMANDS, MillService  # noqa: E402
from rawshan.processes.milling import programs as P, servo  # noqa: E402
from rawshan.processes.milling.machine import COMMANDS  # noqa: E402
 
STATIC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "static")
SHARED = os.path.join(ROOT, "apps", "web", "static")       # gcode3d.js и three.js -- общие с панелью Rawshan
PORT = 8100
NAME_ARGS = {"profile", "token", "program", "ucs", "mode", "kind"}         # текстовые аргументы: имя, не путь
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
        if name == "surface_anchor" and k == "pixels":
            if (isinstance(v, list) and len(v) == 3 and
                    all(isinstance(q, list) and len(q) == 2 and
                        all(type(a) is int and 0 <= a < 16384 for a in q) for q in v)):
                args[k] = v
        elif k in ("marks", "servo_fast", "confirm"):
            if type(v) is bool:
                args[k] = v
        elif k == "dir":
            if isinstance(v, str) and v in JOG_DIRS:
                args[k] = v
        elif k in NAME_ARGS:
            if isinstance(v, str) and v.strip() and len(v) <= 120 and not any(c in v for c in "/\\\0"):
                args[k] = v.strip()
        elif type(v) in (int, float) and -sys.float_info.max <= v <= sys.float_info.max:
            args[k] = v
    return args


def _preview(name):
    # Дайджест именно того текста, который видит оператор, как в P.parse_saved.
    text = P.load_text(name)
    return dict(P.preview(name, text), digest=hashlib.sha256(text.encode("utf-8")).hexdigest())
 
 
def tile_tag():
    """Скрипт плитки с версией файла: после git pull браузер берёт новый, а не из кэша."""
    try:
        v = int(os.path.getmtime(os.path.join(STATIC, "mill-tile.js")))
    except OSError:
        v = 0
    return f'<script src="/mill/static/mill-tile.js?v={v}" defer></script>'


def create_app(service=None, controller=CONTROLLER_HOST, pendant=True, *, offline=False):
    if offline:
        pendant = False
    upstream = f"http://{controller}"

    @contextlib.asynccontextmanager
    async def lifespan(app: FastAPI):
        app.state.client = httpx.AsyncClient(base_url=upstream, timeout=20.0, follow_redirects=False)
        app.state.forwarders = await start_forwarders(controller, FORWARD_PORTS) if pendant else []
        try:
            yield
        finally:
            if service is None:
                await asyncio.to_thread(app.state.svc.shutdown)
            for srv in app.state.forwarders:
                srv.close()
            await app.state.client.aclose()

    app = FastAPI(title="Rawshan -- фрезеровщик", lifespan=lifespan, docs_url=None, redoc_url=None, openapi_url=None)
    app.state.svc = service or MillService(host=controller)
    os.makedirs(STATIC, exist_ok=True)
    app.mount("/mill/static", _RevalidatedStatic(directory=STATIC), name="mill-static")
    app.mount("/mill/shared", StaticFiles(directory=SHARED), name="mill-shared")
 
    def _err(e, code=400):
        return JSONResponse({"error": str(e)}, status_code=code)
 
    @app.get("/")
    async def root():
        return RedirectResponse("/mill/" if offline else "/ui/")
 
    @app.get("/mill/")
    async def page():
        return FileResponse(os.path.join(STATIC, "index.html"), headers={"Cache-Control": "no-cache"})
 
    # --- состояние и команды -----------------------------------------------------
    @app.get("/mill/api/trace/{trace_id}.zip")
    async def trace_zip(trace_id: str, request: Request):
        trace = request.app.state.svc.machine.trace
        if not trace or trace.id != trace_id or not trace.ready or not trace.path.is_file():
            return _err("Нет готового архива этого запуска", 404)
        return FileResponse(trace.path, filename="mill-" + trace.id + ".zip", headers=NO_STORE,
                            media_type="application/zip")

    @app.get("/mill/api/state")
    async def state(request: Request):
        return JSONResponse(dict(request.app.state.svc.snapshot(), offline=offline), headers=NO_STORE,
                            media_type="application/json; charset=utf-8")

    @app.get("/mill/api/calibration/{rev}.jpg")
    async def calibration_image(rev: int):
        image = app.state.svc.calib.image
        if not image or image[0] != rev:
            return Response(status_code=404)
        return Response(image[1], media_type="image/jpeg", headers=NO_STORE)

    @app.get("/mill/api/stock/{rev}.jpg")
    async def stock_image(rev: int):
        image = app.state.svc.stock.image
        if not image or image[0] != rev:
            return Response(status_code=404)
        return Response(image[1], media_type="image/jpeg", headers=NO_STORE)

    @app.get("/mill/api/demo/stock")
    async def stock_demo():
        def demo():
            from rawshan.processes.milling import stock
            shot = stock.demo_shot()
            return dict(example=True, result=stock.detect(shot),
                        jpeg="data:image/jpeg;base64," + base64.b64encode(shot.jpeg).decode("ascii"))
        try:
            return JSONResponse(await asyncio.to_thread(demo), headers=NO_STORE)
        except (ValueError, RuntimeError, ImportError) as e:
            return _err(e)

    @app.get("/mill/api/demo/surface")
    async def surface_demo(a4: bool = False):
        from apps.mill.prep_demo import surface_example
        def demo():
            if not a4:
                return surface_example()
            from rawshan.processes.milling.gcode import parse
            with open(os.path.join(ROOT, "Gerb_A4", "Gerb_A4_V30.nc"), encoding="utf-8") as src:
                return surface_example(parse(src.read()))
        try:
            return JSONResponse(await asyncio.to_thread(demo), headers=NO_STORE)
        except (ValueError, RuntimeError, OSError) as e:
            return _err(e)
 
    @app.get("/mill/api/surface/{rev}.jpg")
    async def surface_image(rev: int, request: Request):
        machine = request.app.state.svc.machine
        survey = machine.survey
        shot = survey.shot if survey else None
        if shot is None or machine.surface_rev != rev:
            return Response(status_code=404)
        return Response(shot.jpeg, media_type="image/jpeg", headers=NO_STORE)

    @app.post("/mill/api/heartbeat")
    async def heartbeat(request: Request):
        owner = (await _json(request)).get("owner")
        if type(owner) is int and owner > 0:
            request.app.state.svc.heartbeat(owner)
        else:
            request.app.state.svc.heartbeat()
        return {"ok": True}
 
    @app.post("/mill/api/cmd/{name}")
    async def cmd(name: str, request: Request):
        if offline and name not in ("program", "stop"):
            return _err("Автономный просмотр. Оборудование отключено", 403)
        if name not in ALL_COMMANDS:
            return JSONResponse({"ok": False, "error": f"unknown command {name}"}, status_code=404)
        body = await _json(request)
        svc = request.app.state.svc
        expected = None
        if name in ("run", "check", "ucs_goto") and "expected" in body:
            expected = body.pop("expected")
            fields = {"program", "mode", "digest"} if name == "run" else {"program", "digest"}
            if not isinstance(expected, dict) or set(expected) != fields or not all(
                    isinstance(v, str) and 0 < len(v) <= 120 for v in expected.values()):
                return _err("Проверьте выбранную программу и режим")
        # Do not accept a button pressed in different part axes, even if the
        # program and point number are unchanged. Recheck on the service thread.
        axes_rev = None
        if name in ("part_frame", "ucs_goto") or (name in ("jog", "jog_step") and body.get("frame") == 1):
            axes_rev = body.pop("axes_rev", None)
            if type(axes_rev) is not int or not 0 < axes_rev < 2**53:
                return _err("Нужны актуальные оси детали. Обновите страницу")
        args = command_args(name, body)
        if name in calibration.COMMANDS:
            if set(body) != set(args):
                return _err("Неизвестные параметры калибровки")
            try:
                calibration.validate(name, args)
            except ValueError as exc:
                return _err(str(exc))
        if name == "part_frame" and (set(body) != ALL_COMMANDS[name] or set(args) != ALL_COMMANDS[name]
                or args["kind"] not in ("table", "level", "wall", "ucs") or type(args["turn"]) is not int
                or args["turn"] not in (0, 90, 180, 270) or (args["kind"] == "ucs" and args["turn"])):
            return _err("Проверьте направление X и Y")
        if name in ("level_measure", "ucs_camera") and body:
            return _err("Команда выполняется без параметров")
        if name == "level_turn" and (set(body) != {"rev"} or type(args.get("rev")) is not int):
            return _err("Обновите снимок поверхности")
        if name == "stock_capture" and body:
            return _err("Снимок Ferret выполняется без параметров")
        fields = ALL_COMMANDS[name]
        if name in ("surface_setup", "surface_setup_start"):
            if "grid_wait" not in body:  # Older panels only support +12 mm.
                fields = fields - {"grid_wait"}
            elif (type(args.get("grid_wait")) is not int or args["grid_wait"] not in (9, 12)
                  or (args["grid_wait"] == 9 and args.get("size") not in (3, 5))):
                return _err("Проверьте высоту ожидания сетки")
        if name in ("surface_rescan", "surface_verify", "surface_adaptive", "surface_discard", "surface_shift",
                    "surface_extend", "surface_extend_start", "surface_expand",
                    "surface_setup", "surface_setup_start", "surface_plan", "surface_control", "surface_start", "surface_step",
                    "surface_next", "surface_hold", "surface_release") and (
                set(body) != fields or set(args) != fields):
            return _err("Неполная команда обхода поверхности")
        if name in ("surface_setup", "surface_setup_start") and (
                type(args["turn"]) is not int or args["turn"] not in (0, 90, 180, 270)):
            return _err("Проверьте направление X и Y")
        if name in ("surface_rescan", "surface_verify", "surface_adaptive", "surface_control", "surface_extend"):
            counts = {"surface_verify": (1, 2, 3), "surface_adaptive": (1, 2, 5, 7)}.get(name)
            if (not 20 <= args["clearance"] <= 80 or
                    (counts and (type(args["count"]) is not int or args["count"] not in counts))):
                return _err("Проверьте высоту перехода и число касаний")
        if name.startswith("surface_") and (type(args.get("rev")) is not int or set(body) != set(args)):
            return _err("Неполная команда измерения поверхности")
        if name in ("tune", "use_tuning") and (set(body) != ALL_COMMANDS[name] or
                set(args) != ALL_COMMANDS[name] or args.get("period_ms") not in (10, 20)):
            return _err("Проверьте параметры подбора")
        if name == "surface_anchor":
            keys = set(args) - {"rev"}
            if keys != {"pixels"} and (keys != {"n", "u", "v"} or args["n"] not in (1, 2, 3, 4)
                                       or any(type(args[k]) is not int or args[k] < 0 for k in ("u", "v"))):
                return _err("Укажите метку на ИК-снимке")
        # Не подставлять значения по умолчанию вместо испорченных полей.
        # Например, потерянный frame=1 иначе дал бы джог в осях базы.
        if name in ("run", "limits", "program", "ucs_point", "ucs_point_clear", "ucs_goto",
                    "zero_here", "tool_axis", "speed", "mode", "jog", "jog_step"):
            required = {"run": {"lift"}, "limits": set()}.get(name, ALL_COMMANDS[name])
            if not args or set(body) != set(args) or not required.issubset(args):
                return _err(f"Неполные или некорректные параметры команды «{name}»")
        if name == "run":
            if "period_ms" in args and args["period_ms"] not in servo.PERIODS_MS:
                return _err("Период ServoEsJ должен быть 10, 20 или 40 мс")
            line = args.get("from_line", 0)
            force = args.get("force", 0)
            if args.get("servo_fast") and (args.get("period_ms") != 10 or force):
                return _err("Ускоренный расчёт доступен только для ServoEsJ 10 мс без force")
            if not 0 <= args["lift"] <= 100 or force not in (0, 1) or force and not args["lift"]:
                return _err("Укажите подъём от 0 до 100 мм. Для резки нужен явный ноль без force")
            if not float(line).is_integer() or line < 0:
                return _err("Номер строки должен быть целым числом от нуля")
        if name in ("ucs_point", "ucs_point_clear") and args["n"] not in (1, 2, 3, 4):
            return _err("Укажите номер точки от 1 до 4")
        if name == "ucs_goto" and args["n"] not in (2, 3, 4):
            return _err("Укажите номер точки от 2 до 4")
        if name in ("jog", "jog_step"):
            if args["frame"] not in (0, 1) or not JOG_SPEED[0] <= args["speed"] <= JOG_SPEED[1]:
                return _err("Проверьте оси и скорость джога")
            if name == "jog_step" and not JOG_STEP[0] <= args["dist"] <= JOG_STEP[1]:
                return _err("Проверьте шаг джога")
        if axes_rev is not None:
            args["axes_rev"] = axes_rev
        if expected is not None:
            args["expected"] = expected
        svc.heartbeat()
        if svc.command(name, **args) is False:
            return _err("Команда уже обрабатывается или идёт остановка", 409)
        return {"ok": True}
 
    # --- программы G-code (без робота) -----------------------------------------
    @app.post("/mill/api/optimize")
    async def optimize(request: Request):
        body = await _json(request)
        required = {"name", "digest"}
        save = set(body) == required | {"candidate", "confirmed"}
        if not save and set(body) != required:
            return _err("Для сравнения откройте программу, для сохранения подтвердите результат")
        try:
            out = await asyncio.to_thread(P.optimize_saved, **body, save_copy=save)
        except (ValueError, OSError) as exc:
            return _err(exc)
        return JSONResponse(out, headers=NO_STORE)

    @app.get("/mill/api/material")
    async def api_material(name: str, digest: str, request: Request, period_ms: int = 10, review: bool = False):
        def read():
            snapshot = getattr(request.app.state.svc, "snapshot", None)
            state = snapshot().get("machine") if snapshot else None
            return JSONResponse(P.material_program(name, P.load_text(name), digest, state, period_ms=period_ms, review=review), headers=NO_STORE)
        try:
            return await asyncio.to_thread(read)
        except (P.ProgramError, OSError, ValueError) as e:
            return _err(e)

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
            out = await asyncio.to_thread(_preview, name)
        except P.ProgramError as e:
            return _err(e)
        except Exception as e:
            log.exception("G-code upload failed")
            return _err(e, 500)
        return JSONResponse(out, headers=NO_STORE)
 
    @app.get("/mill/api/program")
    async def api_program(name: str):
        try:
            out = await asyncio.to_thread(_preview, name)
        except P.ProgramError as e:
            return _err(e, 404)
        except Exception as e:
            log.exception("G-code preview failed")
            return _err(e, 500)
        return JSONResponse(out, headers=NO_STORE)
 
    if offline:
        return app  # no controller proxy or pendant

    # --- родной пульт контроллера (как в apps/web/server.py) + плитка Milling -----------------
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
            return HTMLResponse(f"<h3>Rawshan: контроллер {controller} недоступен ({e.__class__.__name__})</h3>"
                                '<p><a href="/mill/">Страница фрезеровщика без пульта</a></p>', status_code=502)
        html = r.text
        if "/mill/static/mill-tile.js" not in html:
            tag = tile_tag()
            html = html.replace("</body>", tag + "\n</body>", 1) if "</body>" in html else html + tag
        return HTMLResponse(html, status_code=r.status_code, headers={"Cache-Control": "no-store"})

    @app.api_route("/ui/{path:path}", methods=["GET", "HEAD"])
    async def ui_assets(path: str, request: Request):
        return await proxy(request, f"/dist/{path}")

    # всё остальное -- контроллеру (API пульта); регистрируется последним
    @app.api_route("/{path:path}", methods=["GET", "POST", "PUT", "PATCH", "DELETE", "OPTIONS", "HEAD"])
    async def passthrough(path: str, request: Request):
        return await proxy(request, f"/{path}")

    return app
 
 
if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description="Rawshan: фрезеровщик (пульт + плитка Milling)", allow_abbrev=False)
    ap.add_argument("--offline", action="store_true", help="Только локальная подготовка, без робота и камеры")
    ap.add_argument("--controller", default=CONTROLLER_HOST)
    ap.add_argument("--port", type=int, default=PORT)
    args = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
                        datefmt="%H:%M:%S")
    if args.offline:
        # Local example in the isolated simulation directory, never overwrite a user's file.
        sample = "Gerb_A4_V30.nc"
        if not os.path.exists(os.path.join(P.folder(), sample)):
            with open(os.path.join(ROOT, "Gerb_A4", sample), encoding="utf-8") as src:
                P.save(sample, src.read())
        print(f"Подготовка без оборудования http://127.0.0.1:{args.port}/mill/#prep")
    else:
        print(f"Фрезеровщик: http://localhost:{args.port}/ui/  (пульт + Milling), "
              f"http://localhost:{args.port}/mill/  (только фрезеровщик). Общий сервер Rawshan закройте.")
    uvicorn.run(create_app(controller=args.controller, offline=args.offline),
                host="127.0.0.1" if args.offline else "0.0.0.0", port=args.port, log_level="warning")
