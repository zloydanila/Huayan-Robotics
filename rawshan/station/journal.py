"""Bounded station history. Export is always explicit and runs outside the station loop."""
from collections import deque
import io
import json
import math
import threading
import time
import zipfile


class Journal:
    def __init__(self, capacity=18000):
        self._events = deque(maxlen=capacity)
        self._lock = threading.Lock()
        self._start = time.monotonic()
        self._count = 0

    def add(self, event, **fields):
        with self._lock:
            self._count += 1
            self._events.append(dict(t=round(time.monotonic()-self._start, 6), event=event, **fields))

    def command(self, name, args):
        # Exclude uploaded files, descriptions, prompts, addresses and free text.
        params = {k: v for k, v in args.items() if isinstance(v, (int, float))
                  and -1e12 <= v <= 1e12 and math.isfinite(v)}
        self.add("command", name=name, params=params)

    def export(self):
        with self._lock:
            events = list(self._events)
            skipped = self._count - len(events)
        out = io.BytesIO()
        with zipfile.ZipFile(out, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=1) as archive:
            archive.writestr("summary.json", json.dumps(dict(type="station", version=1, skipped=skipped,
                                                             count=len(events))))
            with archive.open("events.jsonl", "w") as stream:
                for record in events:
                    stream.write((json.dumps(record, ensure_ascii=False, default=str) + "\n").encode())
        return out.getvalue()
