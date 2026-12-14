"""Read-only material preview in --sim. Does not read the user's runs."""
from functools import lru_cache
import gzip
import json
from threading import Lock

from fastapi import HTTPException, Response


def register(app):
    @app.get("/rawshan/api/plaster-sim")
    @lru_cache(maxsize=4)
    def wall(layer: int = 5, width: int = 60, limit: int = 10, opening: bool = False, constant: bool = False):
        from experiments.sim.plaster_preview import preview
        try:
            return preview(layer, width, limit, opening, constant)
        except ValueError as exc:
            raise HTTPException(422, str(exc)) from exc

    lock = Lock()

    @lru_cache(maxsize=4)
    def packed(*args):
        from experiments.sim.plaster_cycle import cycle
        result = cycle(*args)
        return gzip.compress(json.dumps(result, allow_nan=False, separators=(",", ":")).encode(), compresslevel=2)

    @app.get("/rawshan/api/plaster-sim/cycle")
    def wall_cycle(layer: int = 5, width: int = 60, limit: int = 10, opening: bool = False,
                   constant: bool = False, speed: int = 100, noise: float = .4, auto: bool = False,
                   mix: str = "ideal", rest: int = 45, rule: bool = True):
        try:
            with lock:
                content = packed(layer, width, limit, opening, constant, speed, noise, auto, mix, rest, rule)
        except ValueError as exc:
            raise HTTPException(422, str(exc)) from exc
        return Response(content, media_type="application/json", headers={"Content-Encoding": "gzip"})

    @lru_cache(maxsize=3)
    def packed_wall(*args):
        from experiments.sim.plaster_whole import whole
        return gzip.compress(json.dumps(whole(*args), allow_nan=False, separators=(",", ":")).encode(),
                             compresslevel=2)

    @app.get("/rawshan/api/plaster-sim/whole")
    def full_wall(layout: str = "both", mix: str = "normal", rest: int = 45,
                  rule: bool = True, noise: float = .4, seams: bool = True):
        try:
            with lock:
                content = packed_wall(layout, mix, rest, rule, noise, seams)
        except ValueError as exc:
            raise HTTPException(422, str(exc)) from exc
        return Response(content, media_type="application/json", headers={"Content-Encoding": "gzip"})
