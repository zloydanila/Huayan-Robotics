"""Diagnostic sparse stereo on a stationary, textured plane. Never export to a toolpath."""
import cv2
import numpy as np


def geometry(left, right):
    a, b = left.get_intrinsic(), right.get_intrinsic()
    pose = left.get_extrinsic_to(right)
    translation = np.asarray(pose.transform, dtype=float).reshape(3)
    rotation = np.asarray(pose.rot, dtype=float).reshape(3, 3)
    params = np.array([[p.fx, p.fy, p.cx, p.cy] for p in (a, b)])
    if (not all((p.width, p.height) == (1280, 800) for p in (a, b))
            or not np.isfinite(params).all() or not np.allclose(params[0], params[1], atol=.01)
            or not np.allclose(rotation, np.eye(3), atol=1e-4)
            or not np.allclose(translation[1:], 0, atol=.01)
            or not 1 < -translation[0] < 200 or not 100 < a.fx < 3000
            or not 0 < a.cx < 1280 or not 0 < a.cy < 800):
        raise RuntimeError("SDK не подтвердил геометрию параллельной стереопары")
    return float(-translation[0]*a.fx), float(a.cx), float(a.cy)


def peak(values, i):
    before, mid, after = map(float, values[i-1:i+2])
    curvature = 2*mid-before-after
    return .5*(after-before)/curvature if curvature > 1e-6 else 0.


def match(a, b, x, y, *, v=8):
    # Search both signs, including zero, so a mirrored or duplicate image is not forced into range.
    r = 12
    if y < r+v or y+r+v >= a.shape[0]:
        return None
    block = a[y-r:y+r+1, x-r:x+r+1]
    if block.std() < 5:
        return None
    stripe = b[y-r-v:y+r+v+1, :]
    score = cv2.matchTemplate(stripe, block, cv2.TM_CCOEFF_NORMED)
    _, best, _, (i, j) = cv2.minMaxLoc(score)
    if best < .78 or i == 0 or i == score.shape[1]-1 or not 0 < j < 2*v:
        return None
    dx, dy = peak(score[j], i), peak(score[:, i], j)
    score[:, max(0, i-4):i+5] = -1
    if best - score.max() < .06:
        return None
    return i+r+dx, y+j-v+dy


def evaluate(left, right, geom):
    fb, cx, cy = geom
    rows = []
    for y in range(240, 561, 40):
        for x in range(440, 841, 40):
            q = match(left, right, x, y)
            if q is None:
                continue
            back = match(right, left, round(q[0]), round(q[1]))
            if back is None or np.hypot(back[0]-x, back[1]-y) > 1.25:
                continue
            rows.append((x-cx, y-cy, x-q[0], abs(y-q[1])))
    if len(rows) < 30:
        raise ValueError(f"Мало однозначных совпадений ({len(rows)}/99, минимум 30)")
    p = np.array(rows)
    d, vertical = np.median(p[:, 2:], axis=0)
    if d <= 0 or not 120 < fb/d < 500 or vertical > .8:
        raise ValueError(f"Проверьте геометрию ИК. Сдвиг X {d:.2f} px, отклонение Y {vertical:.2f} px")
    valid = (p[:, 3] <= 1.25) & (p[:, 2] > fb/500) & (p[:, 2] < fb/120)
    # Disparity of a plane is affine in rectified image coordinates.
    design = np.column_stack((p[:, :2], np.ones(len(p))))
    keep = valid.copy()
    for _ in range(4):
        if keep.sum() < 30 or keep.sum() < .7*len(rows):
            raise ValueError(f"Мало точек одной плоскости ({keep.sum()}/{len(rows)})")
        for sx in (-1, 1):
            for sy in (-1, 1):
                if (keep & (p[:, 0]*sx > 30) & (p[:, 1]*sy > 30)).sum() < 3:
                    raise ValueError("Недостаточно точек вокруг центра мишени")
        fit = np.linalg.lstsq(design[keep], p[keep, 2], rcond=None)[0]
        predicted = design @ fit
        residual = np.abs(predicted-p[:, 2])
        limit = np.clip(4*np.median(residual[keep]), .65, 3.)
        updated = valid & (residual <= limit)
        if np.array_equal(updated, keep):
            break
        keep = updated
    else:
        raise ValueError("Неустойчивое приближение плоскости")
    if not fb/500 < fit[2] < fb/120:
        raise ValueError("Центр плоскости вне диапазона")
    dz = np.abs(fb/p[keep, 2] - fb/predicted[keep])
    return fb/fit[2], np.percentile(dz, 95), keep.sum(), vertical


def diagnose(left, right):
    """Wider search on a single rejected pair. Never feed these matches to the depth fit."""
    for name, image in (("слева", left), ("справа", right)):
        roi = image[200:600, 160:1120]
        lo, hi = np.percentile(roi, [5, 95])
        blocks = roi.reshape(16, 25, 40, 24).std(axis=(1, 3))
        print(f"ИК {name}: яркость P5–P95 {lo:.0f}–{hi:.0f} из 255, "
              f"контрастных участков {100*np.mean(blocks >= 5):.0f}%")
    offsets = []
    for y in range(240, 561, 80):
        for x in range(440, 841, 80):
            q = match(left, right, x, y, v=48)
            if q is None:
                continue
            back = match(right, left, round(q[0]), round(q[1]), v=48)
            if back is not None and np.hypot(back[0]-x, back[1]-y) <= 1.25:
                offsets.append(q[1]-y)
    print(f"Диагностика ±48 px: взаимных совпадений {len(offsets)}/30.")
    if len(offsets) >= 8:
        print(f"Медиана сдвига Y справа относительно левого кадра {np.median(offsets):+.2f} px.")


def report(pairs, geom, *, raw_ferret=False):
    if len(pairs) < 5:
        raise RuntimeError("Мало пар с совпадающими и возрастающими метками времени")
    if raw_ferret:
        print("Ferret Y8: коррекция зеркальности обоих ИК-кадров по X.")
    results = []
    rejected = None
    for n, pair in enumerate(pairs, 1):
        images = [np.frombuffer(data, np.uint8).reshape(800, 1280) for data in pair]
        if raw_ferret:
            # Raw Y8 skips the SDK frame processors. G2PropertyAccessors describes both
            # IR sensors as hardware-mirrored. G2AlgParamManager reports non-mirrored
            # intrinsics. Normalize pixels once; do not swap sensors or take abs(disparity).
            images = [cv2.flip(im, 1) for im in images]
        try:
            results.append(evaluate(*images, geom))
        except ValueError as exc:
            rejected = (n, images)
            print(f"Пара {n} отклонена. {exc}")
    if len(results) < 5:
        print(f"Проверка ИК по отклонённой паре {rejected[0]}")
        diagnose(*rejected[1])
        raise RuntimeError("Нет пяти пригодных измерений. Оценка глубины не выдана")
    z, err, count, dy = np.array(results).T
    print(f"Пар принято {len(z)}/{len(pairs)}, минимум точек на плоскости {int(min(count))}/99.")
    print(f"ИК по вертикали, медиана {np.median(dy):.2f} px. Отклонение от плоскости P95 до {max(err):.3f} мм.")
    print("Z принятых пар, мм: " + ", ".join(f"{value:.2f}" for value in z))
    print(f"Размах между парами {np.ptp(z):.3f} мм.")
    # Repeatability screen for this stationary diagnostic, not a milling tolerance.
    if np.ptp(z) > 1.0:
        raise RuntimeError("Размах Z больше 1 мм. Проверьте неподвижность камеры и листа. Итоговый Z не выдан.")
    print(f"Оценка Z в центре левого кадра {np.median(z):.2f} мм.")
    print("Только диагностика. Точность в миллиметрах без сравнения с эталоном неизвестна.")
