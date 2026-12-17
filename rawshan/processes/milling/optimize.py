"""Reorder whole, explicitly delimited engraving strokes. Never emit new moves.

This is deliberately narrower than gcode.parse. The operator must also confirm that
the job is single-pass engraving and the whole transfer plane is unobstructed.
"""
import math
import re
from dataclasses import dataclass

import numpy as np

from . import gcode

_MAX_STROKES = 4096    # the precedence matrix is quadratic, at most 16 MiB
_MAX_LINES = 100_000
_WORD = re.compile(r"([A-Z])\s*([-+]?(?:[0-9]+\.?[0-9]*|\.[0-9]+))")
_MODES = {"G17", "G21", "G90", "G94"}
_EPS = 1e-6


@dataclass(frozen=True)
class _Block:
    source: str
    moves: int


def _commands(lines):
    """Whitelist the entire file, even after M30. Don't let ignored words travel."""
    for line, raw in enumerate(lines, 1):
        if len(raw) > 2048:
            raise ValueError(f"Строка {line} слишком длинная для оптимизации")
        body = re.sub(r"\([^()]*\)", " ", raw).split(";", 1)[0].strip().upper()
        if not body:
            continue
        words = _WORD.findall(body)
        if _WORD.sub("", body).strip() or not words:
            raise ValueError(f"Строка {line}. Неподдерживаемая запись команды")
        codes, params = [], {}
        for letter, value in words:
            if letter == "G" and float(value) in (2, 3, 40, 90.1, 91.1):
                raise ValueError(f"Строка {line}. Сравнение штрихов G1 не поддерживает G{value}. "
                                 "Для контуров с дугами и многопроходного реза сохраните исходный порядок. "
                                 "Проверка пути доступна отдельно в «Фрезеровка → Проверить».")
            if letter in "GM" and value.isdigit() and len(value) <= 3:
                codes.append(letter + str(int(value)))
            elif letter in "XYZFS" and letter not in params and math.isfinite(float(value)):
                params[letter] = float(value)
            else:
                raise ValueError(f"Строка {line}. Повтор или недопустимый параметр {letter}")
        if codes and not params and set(codes) <= _MODES:
            if len(set(codes)) != len(codes):
                raise ValueError(f"Строка {line}. Повтор режима")
            yield line, "modes", set(codes)
        elif len(codes) == 1 and codes[0] in {"G0", "G1", "M3", "M5", "M2", "M30"}:
            yield line, codes[0], params
        else:
            raise ValueError(f"Строка {line}. Нужна одна явная команда гравировки без смены режима")


def _split(text):
    if (not isinstance(text, str) or len(text) > 8_000_000
            or max(text.count("\n"), text.count("\r")) > _MAX_LINES):
        raise ValueError("Для оптимизации нужна программа до 8 млн символов и 100 000 строк")
    lines = text.splitlines(keepends=True)
    if len(lines) > _MAX_LINES:
        raise ValueError("Для оптимизации разделите программу на части до 100 000 строк")
    commands = _commands(lines)
    eof = (len(lines) + 1, None, {})
    line, op, args = next(commands, eof)
    modes = set()
    while op == "modes":
        if modes & args:
            raise ValueError(f"Строка {line}. Повтор режима")
        modes.update(args)
        line, op, args = next(commands, eof)
    if not {"G21", "G90", "G94"} <= modes:
        raise ValueError("В начале явно укажите G21 G90 G94 (мм, абсолютные координаты, мм/мин)")
    if op != "G0" or args.keys() != {"Z"} or args["Z"] <= 0:
        raise ValueError(f"Строка {line}. Перед M3 требуется G0 на положительную высоту Z")
    clearance = args["Z"]
    line, op, args = next(commands, eof)
    if op != "M3" or not args.keys() <= {"S"} or args.get("S", 1) <= 0:
        raise ValueError(f"Строка {line}. Ожидается M3 с положительным S или без S")
    head = "".join(lines[:line])
    previous = line
    blocks = []
    line, op, args = next(commands, eof)
    while op == "G0":
        if len(blocks) >= _MAX_STROKES:
            raise ValueError(f"Больше {_MAX_STROKES} штрихов. Разделите программу для оптимизации")
        if args.keys() != {"X", "Y"}:
            raise ValueError(f"Строка {line}. Каждый штрих начинается с отдельного G0 X… Y…")
        line, op, args = next(commands, eof)
        if op != "G1" or args.keys() != {"Z", "F"} or args["Z"] >= 0 or args["F"] <= 0:
            raise ValueError(f"Строка {line}. Для каждого погружения явно укажите G1 Z−… F…")
        line, op, args = next(commands, eof)
        cuts = 0
        while op == "G1":
            if (not args.keys() <= {"X", "Y", "Z", "F"} or not args.keys() & {"X", "Y"}
                    or args.get("Z", -1) >= 0 or args.get("F", 1) <= 0):
                raise ValueError(f"Строка {line}. Нужен штрих G1 по X или Y при отрицательном Z")
            cuts += 1
            line, op, args = next(commands, eof)
        if not cuts or op != "G0" or args != {"Z": clearance}:
            raise ValueError(f"Строка {line}. После штриха нужен отдельный возврат G0 Z{clearance:g}")
        blocks.append(_Block("".join(lines[previous:line]), cuts + 3))
        previous = line
        line, op, args = next(commands, eof)
    if not blocks or op != "M5" or args:
        raise ValueError(f"Строка {line}. Ожидаются штрихи гравировки и M5")
    line, op, args = next(commands, eof)
    if op not in {"M2", "M30"} or args or next(commands, None) is not None:
        raise ValueError(f"Строка {line}. После M5 нужна только команда M30 или M2")
    return head, blocks, "".join(lines[previous:]), clearance


def _decode(text, blocks, clearance):
    """Use the actual mill parser, comparing every stroke independently of its line numbers."""
    prog = gcode.parse(text)
    if prog.errors:
        line, error = prog.errors[0]
        raise ValueError(f"Строка {line}. {error}")
    signatures = []
    pos = 1  # initial G0 Z
    for block in blocks:
        moves = prog.moves[pos:pos + block.moves]
        pos += block.moves
        if (len(moves) != block.moves or moves[0].kind != "rapid" or moves[-1].kind != "rapid"
                or any(p[2] != clearance for p in moves[0].pts) or moves[-1].pts[-1][2] != clearance):
            raise ValueError("Не удалось подтвердить высоту холостых переходов")
        if any(m.pts[0][:2] == m.pts[-1][:2] for m in moves[2:-1]):
            raise ValueError(f"Строка {moves[0].line}. Внутри штриха есть ход без изменения X и Y")
        # Only the XY origin of the incoming G0 can change. Its destination is
        # also the first point of the plunge, included below.
        signatures.append([(m.kind, m.pts, m.feed) for m in moves[1:]])
    if pos != len(prog.moves):
        raise ValueError("Число ходов не совпало с числом команд в штрихах")
    return (prog.moves[0], prog.events, prog.warnings), signatures


def _order(paths):
    """Stable nearest eligible neighbour, then local relocations without reversing cuts."""
    n = len(paths)
    start = np.array([points[0] for points in paths])
    finish = np.array([points[-1] for points in paths])
    lo = np.array([points.min(axis=0) for points in paths])
    hi = np.array([points.max(axis=0) for points in paths])
    if not math.isfinite(math.dist(lo.min(axis=0), hi.max(axis=0)) * (2 * n)):
        raise ValueError("Размеры программы вне числового диапазона")

    # Preserve the input order for touching, nested and overlapping XY boxes.
    # This includes repeat passes and contours surrounding other engraving.
    clash = np.empty((n, n), dtype=bool)
    pending = np.zeros(n, dtype=int)
    for i in range(n):
        clash[i] = ((lo[:, 0] <= hi[i, 0]) & (lo[:, 1] <= hi[i, 1]) &
                    (hi[:, 0] >= lo[i, 0]) & (hi[:, 1] >= lo[i, 1]))
        clash[i, i] = False
        pending[i] = np.count_nonzero(clash[i, :i])

    def distance(a, b):
        return np.hypot(finish[a, 0] - start[b, 0], finish[a, 1] - start[b, 1])

    original = np.arange(n)
    route = original.copy()
    # Fix entry and exit, independent of the current arm and CAM lead-in.
    pending[0] = pending[-1] = -1
    for j in range(1, n - 1):
        prev = route[j - 1]
        pending[prev + 1:] -= clash[prev, prev + 1:]
        costs = distance(prev, original)
        costs[pending != 0] = np.inf
        route[j] = costs.argmin()
        pending[route[j]] = -1

    # Start at the end where a greedy route tends to leave long detours.
    for _ in range(3):
        if not _relocate(route, clash, distance):
            break

    before = float(distance(original[:-1], original[1:]).sum())
    after = float(distance(route[:-1], route[1:]).sum())
    if not math.isfinite(before + after):
        raise ValueError("Длина переходов вне числового диапазона")
    if after + _EPS >= before:
        return original.tolist(), before, before
    # Recheck precedence separately from route construction.
    if (not np.array_equal(np.sort(route), original) or route[0] != 0 or route[-1] != n - 1
            or any(np.any(clash[i, route[:j]] & (route[:j] > i)) for j, i in enumerate(route))):
        raise ValueError("Не удалось сохранить порядок зависимых штрихов")
    return route.tolist(), before, after


def _relocate(route, clash, distance):
    """Move a stroke inside its dependency-free window only for a strict gain."""
    changed = False
    n = len(route)
    for i in route[-2:0:-1].copy():
        pos = int((route == i).argmax())
        deps = np.flatnonzero(clash[i, route])
        sep = deps.searchsorted(pos)
        low = int(deps[sep - 1]) + 1 if sep else 1
        high = int(deps[sep]) if sep < len(deps) else n - 1
        left, right = route[pos - 1], route[pos + 1]
        saved = distance(left, i) + distance(i, right) - distance(left, right)
        if saved <= _EPS:
            continue
        a, b = route[low - 1:high], route[low:high + 1]
        costs = distance(a, i) + distance(i, b) - distance(a, b)
        costs[(a == i) | (b == i)] = np.inf
        k = costs.argmin()
        if costs[k] < saved - _EPS:
            changed = True
            target = low + k
            if target < pos:
                route[target + 1:pos + 1] = route[target:pos]
                route[target] = i
            else:
                route[pos:target - 1] = route[pos + 1:target]
                route[target - 1] = i
    return changed


def optimize(text: str) -> tuple[str, dict]:
    """Return original or shorter G-code and XY transfer metrics, without I/O."""
    head, blocks, tail, clearance = _split(text)
    fixed, signatures = _decode(text, blocks, clearance)
    paths = [np.array([pts[-1][:2] for _, pts, _ in stroke[:-1]]) for stroke in signatures]
    order, before, after = _order(paths)
    moved = sum(i != j for i, j in enumerate(order))
    result = text
    if moved:
        reordered = [blocks[i] for i in order]
        result = head + "".join(block.source for block in reordered) + tail
        new_fixed, new_strokes = _decode(result, reordered, clearance)
        if new_fixed != fixed or new_strokes != [signatures[i] for i in order]:
            raise ValueError("После перестановки изменились команды, подача или геометрия штрихов")
    return result, dict(strokes=len(blocks), changed=bool(moved), moved=moved, clearance_mm=clearance,
                        before_mm=before, after_mm=after, saved_mm=before - after,
                        saved_pct=100 * ((before - after) / before) if before else 0.0)
