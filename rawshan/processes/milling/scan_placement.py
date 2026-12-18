"""Примерка всего рисунка в UCS по исходным измерениям Ferret. Не создаёт карту Z."""
import numpy as np

from rawshan.processes.milling import scan_quality as Q


# Боковые части уже снятых кадров. В сшивку и расчёт глубины они не входят.
PAD = 20
MIN_PREVIEW = .95  # только для иллюстрации; для применения нужны все опоры


def extend(axis):
    step = axis[1] - axis[0]
    rim = step * np.arange(1, PAD + 1)
    return np.r_[axis[0] - rim[::-1], axis, axis[-1] + rim]


def _hits(mask, support):
    """Число пересечений для каждого целого сдвига, без перебора точек G-code."""
    # Оставляем только те положения, где вся сетка входит в снимок без заворота.
    h, w = np.subtract(mask.shape, support.shape) + 1
    spectrum = np.fft.rfft2(mask) * np.fft.rfft2(support, s=mask.shape, axes=(0, 1)).conj()
    return np.rint(np.fft.irfft2(spectrum, s=mask.shape, axes=(0, 1))[:h, :w]).astype(int)


def suggest(xs, ys, surface, off, kerb, counts, conflict, support, path, zero, corners, *,
            fixed_delta=None, scout=False):
    """Ближайший перенос без поворота. Нет надёжных данных — максимум примерка.

    support включает ВСЕ опоры билинейной интерполяции реза, в том числе у
    рамки и текста. На целых шагах сетки перенос этой маски точен. Прямоугольник
    реза нужен отдельно для консервативной проверки выпуклого контура UCS.
    """
    lo, hi = path.min(axis=0), path.max(axis=0)
    usable = surface & ~off & ~kerb & (counts > 0)
    weak = usable & ((counts < 2) | conflict)
    mask = np.select([off, kerb, weak, usable], [2, 3, 4, 1], default=0).astype(np.uint8)
    result = dict(status="unavailable", zero=list(zero), bounds=[*lo.tolist(), *hi.tolist()],
                  corners=None, total=int(support.sum()), grid=dict(
                      x=xs.tolist(), y=ys.tolist(),
                      mask=[row.tobytes().decode("ascii") for row in mask + ord("0")]))
    hits = _hits(off | kerb, support)
    coverage = _hits(usable, support)
    clean = _hits(usable & ~weak, support)
    h, w = hits.shape
    dx, dy = np.meshgrid(xs[:w] - xs[w//2], ys[:h] - ys[h//2])
    dx = np.round(dx, 10)
    dy = np.round(dy, 10)
    dist = np.hypot(dx, dy)
    inside = np.ones_like(dx, bool)
    for x in (lo[0], hi[0]):
        for y in (lo[1], hi[1]):
            test = Q.interior(corners, x + dx, y + dy, -1e-8)
            if test is None:
                inside[:] = False
            else:
                result["corners"] = [list(map(float, corners[k][:2])) for k in (0, 1, 3, 2)]
                inside &= test
    total = result["total"]
    possible = (dist > 0) & (hits == 0) & (coverage >= MIN_PREVIEW * total)
    # При досъёмке координаты уже показаны оператору. Нельзя незаметно
    # подменить их соседним вариантом, даже если его теперь видно лучше.
    threshold = MIN_PREVIEW
    if fixed_delta is not None:
        selected = (dx == fixed_delta[0]) & (dy == fixed_delta[1])
        threshold = .70 if scout else MIN_PREVIEW
        possible = selected & (hits == 0) & (coverage >= threshold * total)
    elif scout and not possible.any():
        # Только разведка с опорой на уже видимую часть рисунка. Допускаем
        # пропуски на дальних сторонах, но не известный фон или кромку.
        threshold = .70
        possible = (~inside & (dx >= 0) & (dy >= 0) & (dist > 0) &
                    (hits == 0) & (coverage >= threshold * total))
    if not total or not possible.any():
        return dict(result, reason="На снятом участке нет места для всего рисунка с отступом от кромки. "
                    "Проверьте размер заготовки, привязку камеры и снимите область с запасом.")
    # Сначала ищем подтверждённое положение. Лишь при его отсутствии показываем
    # неподтверждённое, с явной причиной отказа и без кнопки изменения нуля.
    valid = possible & inside & (clean == total)
    choices = valid
    if not valid.any():
        choices = possible & inside
        if not choices.any():
            choices = possible
    j, i = np.unravel_index(np.argmin(np.where(choices, dist, np.inf)), choices.shape)
    rows, cols = np.nonzero(support)
    where = (j + rows, i + cols)
    if (off | kerb)[where].any() or usable[where].sum() < threshold * total:
        return dict(result, reason="Кромка не подтверждена. Снимите заготовку повторно.")
    delta = [float(dx[j, i]), float(dy[j, i])]
    target = [round(a + b, 10) for a, b in zip(zero[:2], delta)]
    result.update(delta=delta, target=target, inside_ucs=bool(inside[j, i]), status="preview",
                  missing=int((~usable[where]).sum()), single=int((usable & (counts == 1))[where].sum()),
                  conflicts=int((usable & conflict)[where].sum()))
    if not inside[j, i]:
        result["reason"] = "Для подтверждения нужны четыре угла UCS."
        if result["corners"]:
            hull = np.asarray(result["corners"])
            edges = np.roll(hull, -1, axis=0) - hull
            inward = np.column_stack((-edges[:, 1], edges[:, 0])) / np.linalg.norm(edges, axis=1)[:, None]
            box = np.array([[x, y] for x in (lo[0], hi[0]) for y in (lo[1], hi[1])]) + delta
            outside = -np.min(((box[:, None] - hull) * inward).sum(axis=2))
            result["outside_mm"] = round(float(outside), 2)
            result["reason"] = (f"Габарит рисунка выходит за контур UCS на {outside:.1f} мм. "
                                "Проверьте привязку камеры и задайте четыре угла с запасом под весь рисунок.")
    elif not (usable & ~weak)[where].all():
        result["reason"] = "Не все опоры подтверждены двумя согласованными кадрами. Переснимите область с запасом."
    else:
        result.update(status="offer", reason="Весь рез внутри UCS и на измеренной поверхности. "
                      "После сдвига заново снимите карту Z и проверьте путь.")
    return result
