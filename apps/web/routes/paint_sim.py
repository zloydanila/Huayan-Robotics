"""Isolated preview for --sim only. The worker has no station, command channel or robot connection."""
from collections import OrderedDict
import gzip
from pathlib import Path
import threading
import time
import uuid

from fastapi import HTTPException, Request, Response
from fastapi.staticfiles import StaticFiles

ROOT = Path(__file__).resolve().parents[1]
FIXTURES = ROOT.parents[1] / "experiments" / "paint" / "fixtures"
SCENES = ("hood", "box", "low")
LIMITS = dict(standoff=(140, 240), fan=(120, 260), overlap=(25, 70), speed=(100, 450), flow=(80, 300))


def validate(body):
    if not isinstance(body, dict) or body.get("scene") not in SCENES:
        raise HTTPException(422, "Выберите деталь")
    settings = {}
    for key, (lo, hi) in LIMITS.items():
        value = body.get(key)
        if type(value) is not int or not lo <= value <= hi:
            raise HTTPException(422, f"{key} — от {lo} до {hi}")
        settings[key] = value
    return body["scene"], settings


def _result(request, data):
    headers = {"Cache-Control": "no-store", "Vary": "Accept-Encoding"}
    if "gzip" in request.headers.get("accept-encoding", ""):
        headers["Content-Encoding"] = "gzip"
    else:
        data = gzip.decompress(data)
    return Response(data, media_type="application/json", headers=headers)


def register(app):
    app.mount("/rawshan/paint", StaticFiles(directory=str(ROOT / "paint"), html=True), name="paint-preview")
    jobs = OrderedDict()
    lock = threading.Lock()

    def work(job):
        def progress(stage):
            with lock:
                job["stage"] = stage
        try:
            from experiments.paint.playback import compute
            data = compute(job["scene"], job["settings"], progress)
        except Exception as exc:
            with lock:
                job.update(state="error", stage=f"Расчёт остановлен. {str(exc)[:240]}")
        else:
            with lock:
                job.update(state="done", data=data, stage="Готово")

    @app.get("/rawshan/api/paint-sim/demo/{scene}")
    def demo(scene: str, request: Request):
        if scene not in SCENES:
            raise HTTPException(404, "Нет такой детали")
        return _result(request, (FIXTURES / (scene + ".json.gz")).read_bytes())

    @app.post("/rawshan/api/paint-sim/jobs")
    def start(body: dict):
        scene, settings = validate(body)
        with lock:
            for key, job in jobs.items():
                if job["scene"] == scene and job["settings"] == settings and job["state"] != "error":
                    return {"id": key}
            if any(j["state"] == "running" for j in jobs.values()):
                raise HTTPException(409, "Идёт другой расчёт. Дождитесь его завершения.")
            while len(jobs) >= 4:
                jobs.popitem(last=False)
            key = uuid.uuid4().hex
            job = dict(scene=scene, settings=settings, stage="Подготовка", state="running", start=time.monotonic())
            jobs[key] = job
            threading.Thread(target=work, args=(job,), daemon=True, name="paint-preview").start()
            return {"id": key}

    @app.get("/rawshan/api/paint-sim/jobs/{key}")
    def poll(key: str, request: Request):
        with lock:
            job = jobs.get(key)
            if job is None:
                raise HTTPException(404, "Расчёт устарел. Повторите подбор.")
            if job["state"] != "done":
                return dict(state=job["state"], stage=job["stage"], seconds=int(time.monotonic()-job["start"]))
            data = job["data"]
        return _result(request, data)
