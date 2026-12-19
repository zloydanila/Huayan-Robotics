"""One local ZIP per started milling job. The control loop never waits for the writer."""
import hashlib
import json
from pathlib import Path
import queue
import shutil
import threading
import time
import uuid
import zipfile

from rawshan.processes.milling import programs

MAX_EVENTS_BYTES = 512 * 1024**2
MAX_ARCHIVE_BYTES = 2 * 1024**3


def encode(value):
    return json.dumps(value, ensure_ascii=False, separators=(",", ":"), allow_nan=False,
                      default=lambda obj: obj.tolist()).encode("utf-8")


def _write_scan(z, state, scan_folder, reuse, notes):
    """Архив нумеруется в рабочей UCS, исходные папки и их файлы не меняются."""
    surface = state["surface"]
    if reuse:
        info = surface["scan"]["reuse"]
        z.writestr("scan/reuse.json", encode(dict(source=info["source"], frames=info["original"],
                                                ucs=state["ucs"], zero=state["zero"], digest=surface["digest"])))
    for i in range(surface["views"]):
        folder, index, transform = reuse[i] if i < len(reuse) else (scan_folder, i, None)
        for name in ("meta.json", "depth.npz"):
            target = f"scan/shot_{i:02d}/{name}"
            if not folder:
                notes.append("Нет файла " + target)
                continue
            root = Path(folder)
            src = root / f"shot_{index:02d}" / name
            try:
                if (not src.is_file() or any(f.is_symlink() or (hasattr(f, "is_junction") and f.is_junction())
                                             for f in (src, src.parent, root))):
                    notes.append("Нет файла " + target)
                    continue
                if transform is not None and name == "meta.json":
                    with src.open("rb") as stream:
                        raw = stream.read(1024**2 + 1)
                    if len(raw) > 1024**2:
                        raise ValueError("metadata too large")
                    meta = json.loads(raw)
                    meta["source_transform"] = meta["transform"]
                    meta["transform"] = transform
                    z.writestr(target, encode(meta))
                else:
                    z.write(src, target)
            except (OSError, ValueError, TypeError, KeyError, RecursionError):
                notes.append("Не удалось сохранить " + target)


class Trace:
    def __init__(self, root, start, state, job, scan_folder, messages, *, reuse=None):
        self.root = Path(root)
        self.id = uuid.uuid4().hex
        self.path = self.root / (self.id + ".zip")
        self.start = start
        self.closed = self.ready = False
        self.error = ""
        self.dropped = 0
        self.events = queue.Queue(maxsize=4096)
        self.reason = ""
        self.worker = threading.Thread(target=self._write, args=(state, job, scan_folder, messages, reuse),
                                       name="mill-trace", daemon=True)
        self.worker.start()

    def put(self, now, kind, **fields):
        if self.closed or self.error:
            return
        try:
            self.events.put_nowait(dict(t=round(now-self.start, 6), event=kind, **fields))
        except queue.Full:
            self.dropped += 1

    def close(self, now, reason):
        if not self.closed:
            self.reason = reason
            self.duration = round(now-self.start, 6)
            self.closed = True

    def snapshot(self):
        return dict(id=self.id, ready=self.ready, writing=not self.ready and not self.error,
                    error=self.error, dropped=self.dropped, reason=self.reason)

    def _write(self, state, job, scan_folder, messages, reuse):
        part = self.path.with_suffix(".part")
        notes = []
        try:
            self.root.mkdir(exist_ok=True, parents=True)
            if (sum(f.stat().st_size for f in self.root.glob("*.zip")) >= MAX_ARCHIVE_BYTES
                    or shutil.disk_usage(self.root).free < MAX_ARCHIVE_BYTES):
                raise OSError("Мало места или в архиве уже 2 ГБ. Перенесите старые ZIP")
            with zipfile.ZipFile(part, "x", compression=zipfile.ZIP_DEFLATED, compresslevel=1) as z:
                z.writestr("mill_state.json", encode(state))
                z.writestr("messages.json", encode(messages))
                try:
                    text = programs.load_text(job["program"])
                    if hashlib.sha256(text.encode()).hexdigest() == state["check"]["digest"]:
                        z.writestr("program.nc", text)
                    else:
                        notes.append("Файл программы изменён")
                except (ValueError, OSError):
                    notes.append("Файл программы недоступен")
                size = 0
                journal = self.path.with_suffix(".jsonl")
                flush_at = time.monotonic() + 1
                with journal.open("xb", buffering=262144) as out:
                    while True:
                        try:
                            entry = self.events.get(timeout=.05)
                        except queue.Empty:
                            if self.closed and self.events.empty():
                                break
                            continue
                        if size >= MAX_EVENTS_BYTES:
                            self.dropped += 1
                            continue
                        line = encode(entry) + b"\n"
                        out.write(line)
                        size += len(line)
                        if time.monotonic() >= flush_at:
                            out.flush()
                            flush_at = time.monotonic() + 1
                z.write(journal, "events.jsonl")
                z.writestr("commands.json", encode(job["cmds"]))
                if scan_folder or reuse:
                    _write_scan(z, state, scan_folder, reuse or (), notes)
                z.writestr("summary.json", encode(dict(version=1, id=self.id, build=state.get("build"), duration_s=self.duration,
                           reason=self.reason, dropped=self.dropped, notes=notes, lift=job["lift"],
                           from_line=job["from_line"], period_s=job.get("servo", {}).get("dt"),
                           servo_fast=job.get("servo", {}).get("servo_fast", False),
                           min_buffer_points=job.get("servo", {}).get("min_buffer_points"),
                           start_pose=job["start_pose"], depth_units_mm=.05)))
            part.replace(self.path)
            journal.unlink(missing_ok=True)
            self.ready = True
        except Exception as exc:
            self.error = str(exc) or "Не удалось записать диагностику"
            part.unlink(missing_ok=True)
