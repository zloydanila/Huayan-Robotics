"""Read-only material preview in --sim. Does not read the user's runs."""
from functools import lru_cache

from fastapi import HTTPException


def register(app):
    @app.get("/rawshan/api/plaster-sim")
    @lru_cache(maxsize=4)
    def wall(layer: int = 5, width: int = 60, limit: int = 10, opening: bool = False, constant: bool = False):
        from experiments.sim.plaster_preview import preview
        try:
            return preview(layer, width, limit, opening, constant)
        except ValueError as exc:
            raise HTTPException(422, str(exc)) from exc
