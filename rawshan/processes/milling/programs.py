"""G-code programs loaded from the panel: kept in data/milling/programs/<name>, read back by name.

Names are plain file names (letters, digits, space, . _ - and Cyrillic), with a G-code extension; anything
with a path in it is refused, so a request can never reach outside the folder.
"""
import hashlib
import os
import re
import tempfile
import time

from rawshan.core import paths as _paths
from rawshan.processes.milling import gcode as G

EXTS = (".nc", ".gcode", ".ngc", ".tap", ".cnc", ".txt")
MAX_BYTES = 30 * 1024 * 1024
_NAME = re.compile(r"^[\w\- .()Ѐ-ӿ]{1,120}$")


class ProgramError(ValueError):
    pass


def folder() -> str:
    return os.path.join(_paths.MILLING_DIR, "programs")


def clean_name(name: str) -> str:
    name = name.strip() if isinstance(name, str) else ""
    if not name or os.path.basename(name) != name or name in (".", "..") or not _NAME.match(name):
        raise ProgramError("имя файла: буквы, цифры, пробел, . _ - ( ) -- без папок")
    if not name.lower().endswith(EXTS):
        raise ProgramError("файл G-code: " + ", ".join(EXTS))
    return name


def save(name: str, text: str) -> str:
    name = clean_name(name)
    if len(text.encode("utf-8", "replace")) > MAX_BYTES:
        raise ProgramError(f"файл больше {MAX_BYTES // 1024 // 1024} МБ")
    os.makedirs(folder(), exist_ok=True)
    # Readers (including an ongoing check) must see a complete old or new version.
    tmp = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", dir=folder(), encoding="utf-8",
                                         newline="\n", suffix=".part", delete=False) as f:
            tmp = f.name
            f.write(text)
        os.replace(tmp, os.path.join(folder(), name))
        tmp = None
    finally:
        if tmp is not None:
            os.unlink(tmp)
    return name


def load_text(name: str) -> str:
    path = os.path.join(folder(), clean_name(name))
    if not os.path.isfile(path):
        raise ProgramError("нет такой программы")
    with open(path, encoding="utf-8", errors="replace") as f:
        return f.read()


def parse_saved(name):
    """Bind the check to the content read, even if an upload overwrites the same name."""
    text = load_text(name)
    return G.parse(text), hashlib.sha256(text.encode("utf-8")).hexdigest()


def listing(limit: int = 30) -> list:
    """Loaded programs, newest first: name, size, when."""
    try:
        names = [n for n in os.listdir(folder()) if n.lower().endswith(EXTS)]
    except OSError:
        return []
    items = []
    for n in names:
        st = os.stat(os.path.join(folder(), n))
        items.append(dict(name=n, bytes=st.st_size, mtime=st.st_mtime,
                          saved_at=time.strftime("%Y-%m-%d %H:%M", time.localtime(st.st_mtime))))
    items.sort(key=lambda d: -d["mtime"])
    return items[:limit]


def preview(name: str, text: str = None, rapid_mm_s: float = 50.0) -> dict:
    """Parse a program (given text, or the saved one) -> what the panel's preview shows."""
    prog = G.parse(text if text is not None else load_text(name))
    d = G.preview_data(prog, rapid_mm_s=rapid_mm_s)
    d.update(name=name, ok=prog.ok, lines=prog.lines)
    return d
