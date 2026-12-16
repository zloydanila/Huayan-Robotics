"""G-code programs loaded from the panel: kept in data/milling/programs/<name>, read back by name.

Names are plain file names (letters, digits, space, . _ - and Cyrillic), with a G-code extension; anything
with a path in it is refused, so a request can never reach outside the folder.
"""
import hashlib
import math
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


def material_program(name, text, digest, machine=None, *, archive=False, ucs_zero=False,
                     period_ms=None, lift_mm=0., review=False):
    """Full parser polylines. The usual viewer may round or thin arc samples."""
    name = clean_name(name)
    if hashlib.sha256(text.encode("utf-8")).hexdigest() != digest:
        raise ProgramError("Файл изменился. Откройте G-code заново")
    prog = G.parse(text)
    if not prog.ok or not prog.moves:
        raise ProgramError("Для расчёта нужна программа с перемещениями без ошибок")
    if sum(len(m.pts)-1 for m in prog.moves) > 400_000:
        raise ProgramError("Больше 400 000 отрезков. Разделите программу для просмотра")
    if any(e.kind == "tool" and e.line > prog.moves[0].line for e in prog.events):
        raise ProgramError("Расчёт поддерживает одну фрезу. Разделите программу по сменам инструмента")
    header = text[:1024].upper()
    vtool = re.search(r"\(V([\d.]+) INCLUDED ANGLE - ([\d.]+) MM FLAT TIP\)", header)
    tool = None
    if vtool and all(re.fullmatch(r"\d+(?:\.\d+)?", v) for v in vtool.groups()):
        angle, tip = map(float, vtool.groups())
        if 1 <= angle <= 179 and 0 <= tip <= 50:
            tool = dict(angle=angle, tip=tip)
    # One record per segment. Include G0 to flag rapid moves below the stock face.
    from rawshan.processes.milling.material import setup, playback
    try:
        scene, correction = setup(name, digest, machine, archive=archive, ucs_zero=ucs_zero)
        segments = []
        for m in prog.moves:
            pts = correction.refine(m.pts, scene["zero"]) if correction else m.pts
            if len(segments) + len(pts) - 1 > 400_000:
                raise ProgramError("После поправки Z больше 400 000 отрезков. Разделите программу")
            segments.extend([m.line, int(m.kind == "rapid"), *a, *b] for a, b in zip(pts, pts[1:]))
    except (RuntimeError, ValueError, TypeError, KeyError) as e:
        raise ProgramError(str(e)) from e
    machine = machine or {}
    plan = None
    if machine.get("mode") == "servo" and not scene.get("notice"):
        period = period_ms if period_ms is not None else (
            (machine.get("run") or {}).get("servo") or {}).get("period_ms", 10)
        try:
            plan = playback(prog, scene, correction, machine, period, lift_mm, review=review)
        except (RuntimeError, ValueError, TypeError, KeyError, OverflowError) as exc:
            scene["notice"] = f"Показан G-code без плана ServoEsJ. {exc}"
    if lift_mm and not plan:
        raise ProgramError(scene.get("notice") or "Для прогона с подъёмом нужен план ServoEsJ")
    limits = machine.get("limits") or {}
    rates = {m.line: (limits.get("rapid", 50.) if m.kind == "rapid" else
                      min(m.feed/60., limits.get("feed", math.inf))) for m in prog.moves}
    return dict(name=name, digest=digest, lines=prog.lines, tool=tool, segments=segments, setup=scene,
                playback=plan, rates=rates,
                bounds=prog.bounds("cut") or prog.bounds())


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


def _save_route_copy(name, text):
    """Publish a complete file, exclusively. Never replace an upload or an earlier copy."""
    stem, ext = os.path.splitext(clean_name(name))
    tmp = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", dir=folder(), encoding="utf-8",
                                         newline="\n", suffix=".part", delete=False) as f:
            tmp = f.name
            f.write(text)
        for i in range(1, 1000):
            suffix = ("_opt" if i == 1 else f"_opt_{i}") + ext
            dest = clean_name(stem[:120-len(suffix)] + suffix)
            try:
                os.link(tmp, os.path.join(folder(), dest))
                return dest
            except FileExistsError:
                continue
        raise ProgramError("Слишком много копий с этим именем")
    finally:
        if tmp is not None:
            os.unlink(tmp)


def optimize_saved(name, digest, *, save_copy=False, candidate=None, confirmed=False):
    """No client-provided G-code or metrics. Bind both sides of the comparison by content."""
    from rawshan.processes.milling.optimize import optimize

    name = clean_name(name)
    source = load_text(name)
    if hashlib.sha256(source.encode()).hexdigest() != digest:
        raise ProgramError("Исходный файл изменился. Откройте его заново")
    optimized, metrics = optimize(source)
    result_digest = hashlib.sha256(optimized.encode()).hexdigest()
    if save_copy:
        if not metrics["changed"] or candidate != result_digest or confirmed is not True:
            raise ProgramError("Сначала сравните варианты и подтвердите независимость штрихов и свободные переходы")
        if source != load_text(name):
            raise ProgramError("Исходный файл изменился при пересчёте. Повторите сравнение")
        return dict(name=_save_route_copy(name, optimized), digest=result_digest)

    # Exclude the entry from the program origin, same as the optimizer's XY metric.
    def transfers(text):
        moves = [m for m in G.parse(text).moves if m.kind == "rapid" and m.pts[0][2] == m.pts[-1][2]]
        return [[*m.pts[0][:2], *m.pts[-1][:2]] for m in moves[1:]]

    return dict(metrics=metrics, candidate=result_digest, before=transfers(source), after=transfers(optimized))
