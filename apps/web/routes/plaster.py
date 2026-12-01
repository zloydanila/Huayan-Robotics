"""Plastering's part of the web API: fill plan, walls of several scans, application path, 3D view, PDF report,
plumb. Registered by apps/web/server.py before its catch-all pass-through; URLs unchanged since before the
split (2026-12-02) so the panel did not change. A new process gets its own module next to this one, under
/rawshan/api/<process>/...
"""
import asyncio
import logging
import os

from fastapi import Request
from fastapi.responses import JSONResponse

from rawshan.core import paths as _paths

RUNS_DIR = _paths.RUNS_DIR
WALLS_DIR = _paths.WALLS_DIR
RUN_NAME_RE = _paths.RUN_NAME_RE
FILL_LAYERS_MM = (2.0, 5.0, 10.0)
log = logging.getLogger("rawshan.web.plaster")


def register(app, _json):
    def _lean_handeye(folder):
        """The wall's lean from the camera calibrated on the arm (to_base.wall_lean), as the panel's plumb tile."""
        try:
            from rawshan.calib import to_base
            v = to_base.wall_lean(folder)
        except Exception:
            log.exception("hand-eye lean failed")
            return None
        if v is None:
            return None
        from rawshan.processes.plaster.fill_plan import load_heightmap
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
        from rawshan.processes.plaster.fill_plan import fill_plan_for_run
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
                from rawshan.processes.plaster.plumb import wall_lean_for_run, describe
                lean = await asyncio.to_thread(wall_lean_for_run, os.path.join(RUNS_DIR, run))
                if lean is not None:
                    out["plumb"] = dict(lean, text=describe(lean))
            except Exception:
                log.exception("plumb failed")
        return JSONResponse(out, headers={"Cache-Control": "no-store"})

    # --- walls: several scans merged into one (rawshan/processes/plaster/wall_project.py) ---
    wall_lock = asyncio.Lock()   # one merge at a time (CPU + files)

    def _wall_error(e: Exception):
        return JSONResponse({"error": str(e)}, status_code=400)

    @app.get("/rawshan/api/walls")
    async def api_walls():
        from rawshan.processes.plaster import wall_project as WP
        return JSONResponse(await asyncio.to_thread(WP.list_walls), headers={"Cache-Control": "no-store"})

    @app.post("/rawshan/api/walls")
    async def api_wall_create(request: Request):
        from rawshan.processes.plaster import wall_project as WP
        body = await _json(request)
        return JSONResponse(WP.create_wall(str(body.get("name", ""))))

    @app.get("/rawshan/api/walls/{wid}")
    async def api_wall_get(wid: str):
        from rawshan.processes.plaster import wall_project as WP
        try:
            return JSONResponse(WP.summary(WP.load_wall(wid)) | {"joint": WP.load_wall(wid).get("joint")},
                                headers={"Cache-Control": "no-store"})
        except Exception as e:
            return _wall_error(e)

    @app.post("/rawshan/api/walls/{wid}/add")
    async def api_wall_add(wid: str, request: Request):
        from rawshan.processes.plaster import wall_project as WP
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
        from rawshan.processes.plaster import wall_project as WP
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
        from rawshan.processes.plaster import wall_project as WP
        from rawshan.processes.plaster.fill_plan import fill_plan_for_run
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

    @app.get("/rawshan/api/trajectory")
    async def api_trajectory(run: str = "", wall: str = "", layer: float = 5.0, width: float = 60.0, pass_mm: float = 10.0,
                             plumb: int = 0):
        """Application path from the fill plan (trajectory.py) of a scan or a wall; cached next to it."""
        from rawshan.processes.plaster import trajectory as TR
        if layer not in FILL_LAYERS_MM:
            return JSONResponse({"error": "толщина слоя: 2, 5 или 10 мм"}, status_code=400)
        if width not in TR.WIDTHS_MM or pass_mm not in TR.PASSES_MM:
            return JSONResponse({"error": "полоса 40/60/100 мм, проход 5/10/20 мм"}, status_code=400)
        if wall:
            from rawshan.processes.plaster import wall_project as WP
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
        from rawshan.processes.plaster.surface3d import surface_for_folder
        if layer not in FILL_LAYERS_MM:
            return JSONResponse({"error": "толщина слоя: 2, 5 или 10 мм"}, status_code=400)
        if run:
            if not RUN_NAME_RE.match(run) or not os.path.isdir(os.path.join(RUNS_DIR, run)):
                return JSONResponse({"error": "нет такого скана"}, status_code=404)
            folder = os.path.join(RUNS_DIR, run)
        elif wall:
            from rawshan.processes.plaster import wall_project as WP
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

    @app.get("/rawshan/api/report")
    async def api_report(run: str = "", wall: str = "", layer: float = 5.0):
        """One-page PDF of a scan (?run=) or a wall (?wall=), same numbers as the page."""
        from fastapi.responses import FileResponse
        from rawshan.processes.plaster.report import build_report
        if layer not in FILL_LAYERS_MM:
            return JSONResponse({"error": "толщина слоя: 2, 5 или 10 мм"}, status_code=400)
        try:
            if run:
                if not RUN_NAME_RE.match(run) or not os.path.isdir(os.path.join(RUNS_DIR, run)):
                    return JSONResponse({"error": "нет такого скана"}, status_code=404)
                folder = os.path.join(RUNS_DIR, run)
                plumb = None
                try:
                    from rawshan.processes.plaster.plumb import wall_lean_for_run, describe
                    lean = wall_lean_for_run(folder)
                    plumb = dict(lean, text=describe(lean)) if lean else None
                except Exception:
                    pass
                title = f"Скан {run[6:8]}.{run[4:6]}.{run[:4]} {run[9:11]}:{run[11:13]}"
                path = await asyncio.to_thread(build_report, folder, title, "Rawshan · скан стены", layer, plumb)
                name = f"rawshan_{run}.pdf"
            elif wall:
                from rawshan.processes.plaster import wall_project as WP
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
