"""Milling's part of the web API, under /rawshan/api/milling/...: load a G-code program from the panel, list
the loaded ones, the 3D preview of one (rawshan/processes/milling/programs.py + gcode.py). Works without the
robot: nothing here moves the arm.
"""
import asyncio
import logging

from fastapi import Request
from fastapi.responses import JSONResponse

log = logging.getLogger("rawshan.web.milling")
NO_STORE = {"Cache-Control": "no-store"}


def register(app, _json):
    from rawshan.processes.milling import programs as P

    def _err(e, code=400):
        return JSONResponse({"error": str(e)}, status_code=code)

    @app.get("/rawshan/api/milling/programs")
    async def api_programs():
        return JSONResponse(await asyncio.to_thread(P.listing), headers=NO_STORE)

    @app.post("/rawshan/api/milling/program")
    async def api_program_upload(request: Request):
        """{name, text}: save the program and return its preview."""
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

    @app.get("/rawshan/api/milling/program")
    async def api_program(name: str):
        try:
            out = await asyncio.to_thread(P.preview, name)
        except P.ProgramError as e:
            return _err(e, 404)
        except Exception as e:
            log.exception("G-code preview failed")
            return _err(e, 500)
        return JSONResponse(out, headers=NO_STORE)
