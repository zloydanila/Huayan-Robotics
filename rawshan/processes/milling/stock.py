"""Advisory measurements from one stationary Ferret view. No motion or UCS updates."""
import math

import numpy as np

from rawshan.hw.camera.intrinsics import Intrinsics
from rawshan.processes.milling.surface_camera import Shot, _preview
from rawshan.processes.milling.ucs import rot

MIN_STEP_MM = 5.0
BACK_TOL_MM = 1.5
FACE_TOL_MM = 2.5
MISSING_EDGE = "Не видны все четыре кромки. Оставьте полосу плоского фона вокруг всей заготовки"
MIN_FRAME = .45
MIN_RIM = .55
MIN_COVERAGE = .80


def _rays(uv, k):
    xy = (uv - (k.cx, k.cy)) / (k.fx, k.fy)
    return np.column_stack((xy, np.ones(len(xy))))


def _plane(depth, k, mask):
    """Fit z = ax + by + c after trimming depth outliers. Normal points to the camera."""
    v, u = np.nonzero(mask)
    if len(u) < 400:
        raise ValueError("Недостаточно точек глубины для оценки плоскости")
    stride = max(1, len(u) // 20000)
    u, v = u[::stride], v[::stride]
    xyz = _rays(np.column_stack((u, v)), k) * depth[v, u, None]
    xy1 = np.column_stack((xyz[:, :2], np.ones(len(u))))
    use = np.ones(len(u), dtype=bool)
    for _ in range(4):
        (a, b, c), _, rank, _ = np.linalg.lstsq(xy1[use], xyz[use, 2], rcond=None)
        if rank != 3:
            raise ValueError("Не удалось определить плоскость по глубине")
        residual = np.abs(xyz[:, 2] - (a*xyz[:, 0] + b*xyz[:, 1] + c))
        use = residual <= max(.3, 3 * np.median(residual))
    length = math.hypot(a, b, 1)
    if length > 1.4 or c <= 0:
        raise ValueError("Слишком большой наклон или нестабильная глубина")
    normal = np.array([a, b, -1.]) / length
    v, u = np.ogrid[:k.height, :k.width]
    elevation = (c + depth * (a*((u-k.cx)/k.fx) + b*((v-k.cy)/k.fy) - 1)) / length
    return normal, c/length, elevation


def _object(mask):
    """Close small holes only to find components. Never count them as measured depth."""
    import cv2
    kernel = np.ones((3, 3), np.uint8)
    clean = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_CLOSE, kernel)
    clean = cv2.morphologyEx(clean, cv2.MORPH_OPEN, kernel)
    _, labels, stats, _ = cv2.connectedComponentsWithStats(clean)
    areas = stats[1:, cv2.CC_STAT_AREA]
    if not len(areas) or areas.max() < mask.size * .015:
        raise ValueError(
            "Нет выраженного выступа. Одна доска во весь кадр или её край не подходят. "
            f"Нужна деталь целиком, минимум на {MIN_STEP_MM:g} мм выше фона. Можно перейти сразу к UCS")
    if np.count_nonzero(areas >= mask.size * .002) > 1:
        raise ValueError("В кадре несколько выступающих объектов. Оставьте одну заготовку")
    return labels == (1 + areas.argmax())


def _rectangle(face, k, normal, distance):
    """Fit in millimetres on the face plane, not in the perspective image."""
    import cv2
    contours, _ = cv2.findContours(face.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    contour = max(contours, key=cv2.contourArea)
    rays = _rays(contour.reshape(-1, 2), k)
    denom = rays @ normal
    if np.max(denom) >= -0.1:
        raise ValueError("Плоскость заготовки видна под слишком острым углом")
    xyz = rays * (-distance / denom[:, None])
    y = np.cross([1., 0., 0.], normal)
    y /= np.linalg.norm(y)
    basis = np.stack((np.cross(normal, y), y))
    rect = cv2.minAreaRect((xyz @ basis.T).astype(np.float32))
    corners = cv2.boxPoints(rect).astype(float) @ basis - distance * normal
    if min(rect[1]) < 10 or np.min(corners[:, 2]) <= 0:
        raise ValueError("Слишком мала видимая часть заготовки")
    pixels = corners[:, :2] / corners[:, 2:] * (k.fx, k.fy) + (k.cx, k.cy)
    if cv2.contourArea(contour) < .93 * cv2.contourArea(pixels.astype(np.float32)):
        raise ValueError("Контур не похож на прямоугольник или часть заготовки закрыта")
    # Order the four corners by the more horizontal family of opposite sides.
    axes = pixels[[1, 2]] + pixels[[2, 3]] - pixels[[0, 1]] - pixels[[3, 0]]
    i = np.argmax(np.abs(axes[:, 0]) / np.linalg.norm(axes, axis=1))
    order = np.roll(np.arange(4), -i)
    if axes[i, 0] < 0:
        order = np.roll(order, -2)
    if pixels[order[:2], 1].mean() < pixels[order[2:], 1].mean():
        order = order[::-1]
    return corners[order], pixels[order]


def _edge_support(uv, face, background, valid, margin):
    """Require a measured foreground and backdrop along each edge, including corners."""
    h, w = face.shape
    distances = (("слева", uv[:, 0].min()), ("справа", w-1-uv[:, 0].max()),
                 ("сверху", uv[:, 1].min()), ("снизу", h-1-uv[:, 1].max()))
    cropped = [name for name, distance in distances if distance < margin]
    if cropped:
        raise ValueError(f"Мало места в кадре {', '.join(cropped)}. {MISSING_EDGE}")
    for p, q in zip(uv, np.roll(uv, -1, axis=0)):
        length = np.linalg.norm(q-p)
        if length < 32:
            raise ValueError("Слишком мало пикселей вдоль короткой стороны")
        inward = np.array([q[1]-p[1], p[0]-q[0]]) / length
        edge = p + np.linspace(.02, .98, 96)[:, None] * (q-p)
        # A strip of missing depth can imitate a shorter rectangular blank.
        # A visible side wall is fine if a backdrop is found just beyond it.
        for mask, sign, width, location in ((face, 1, 6, "на детали"), (valid, -1, 3, "у кромки"),
                                             (background, -1, margin, "на фоне")):
            samples = edge[:, None] + inward * (sign * np.arange(1, width + 1)[:, None])
            u, v = np.rint(samples).astype(int).T
            seen = mask[v, u].any(axis=0).reshape(12, 8)
            if np.min(seen.mean(axis=1)) < .625:
                raise ValueError(f"Не хватает данных глубины {location}. {MISSING_EDGE}")


def _check_rim(mask, margin, *, depth_only):
    """Report the weakest border in camera coordinates, never robot axes."""
    sides = (("сверху", mask[:margin]), ("снизу", mask[-margin:]),
             ("слева", mask[:, :margin]), ("справа", mask[:, -margin:]))
    name, fraction = min(((name, side.mean()) for name, side in sides), key=lambda item: item[1])
    if fraction < MIN_RIM:
        what = "Устойчивая глубина" if depth_only else "Плоский фон"
        hint = ("Проверьте блики и расстояние до детали" if depth_only else
                "Покажите весь прямоугольник с плоской подложкой вокруг всех четырёх кромок")
        raise ValueError(f"{what} {name} по краю кадра — {math.floor(fraction*100)}%, "
                         f"нужно от {MIN_RIM:.0%}. {hint}")


def detect(shot):
    """Estimate a single blank in the depth camera frame. No transforms or machine state."""
    import cv2
    if shot.blocked:
        raise ValueError(shot.blocked)
    k = shot.intr
    depth = np.asarray(shot.depth)
    if (k is None or depth.shape != (k.height, k.width) or min(depth.shape) < 64 or
            not np.isfinite([k.fx, k.fy, k.cx, k.cy]).all() or
            not (0 < k.cx < k.width and 0 < k.cy < k.height
                 and k.width*.1 < k.fx < k.width*10 and k.height*.1 < k.fy < k.height*10)):
        raise ValueError("Проверьте размер и параметры калибровки камеры глубины")
    valid = np.isfinite(depth) & (depth > 100) & (depth < 700)
    fraction = valid.mean()
    if fraction < MIN_FRAME:
        raise ValueError(f"Устойчивая глубина на {math.floor(fraction*100)}% кадра, нужно от {MIN_FRAME:.0%}. "
                         "Проверьте блики и расстояние до детали")
    depth = np.where(valid, depth, 0.)
    h, w = depth.shape
    margin = max(8, round(min(h, w)*.02))
    _check_rim(valid, margin, depth_only=True)
    rim = valid.copy()
    rim[margin:-margin, margin:-margin] = False
    _, _, step = _plane(depth, k, rim)
    background = valid & (np.abs(step) <= BACK_TOL_MM)
    _check_rim(background, margin, depth_only=False)

    raised = valid & (step > MIN_STEP_MM / 2)
    candidate = _object(raised) & raised
    height = np.median(step[candidate])
    if height < MIN_STEP_MM:
        measured_mm = f"≈ {height:.2f}".replace(".", ",") if round(height, 2) < MIN_STEP_MM else f"< {MIN_STEP_MM:g}"
        raise ValueError(f"Выступ над фоном {measured_mm} мм, нужно от {MIN_STEP_MM:g} мм. "
                         "Для тонкого листа перейдите к UCS без распознавания")
    normal, distance, residual = _plane(depth, k, candidate)
    measured = candidate & (np.abs(residual) < FACE_TOL_MM)
    if measured.sum() < .85 * candidate.sum():
        raise ValueError("Лицевая сторона неоднородна. Проверьте наклон, рельеф и посторонние предметы")
    face = _object(measured)
    xyz, uv = _rectangle(face, k, normal, distance)
    _edge_support(uv, measured, background, valid, margin)
    inside = np.zeros_like(depth, dtype=np.uint8)
    cv2.fillConvexPoly(inside, np.rint(uv).astype(np.int32), 1)
    # A fixture or a hole on a flat face can hide in a good global coverage score.
    interior = cv2.erode(inside, np.ones((7, 7), np.uint8))
    mismatch = (interior > 0) & valid & ~measured
    if cv2.erode(mismatch.astype(np.uint8), np.ones((5, 5), np.uint8)).any():
        raise ValueError("Разрыв поверхности внутри заготовки. Проверьте отверстия и крепления")
    on_face = measured & (inside > 0)
    coverage = on_face.sum() / inside.sum()
    if coverage < MIN_COVERAGE:
        raise ValueError(f"Глубина внутри контура на {math.floor(coverage*100)}% площади, "
                         f"нужно от {MIN_COVERAGE:.0%}. Проверьте блики и перекрытия")
    low, high = np.percentile(residual[on_face], [5, 95])
    dx, dy = uv[1] + uv[2] - uv[0] - uv[3]
    return dict(
        image_width=w, image_height=h, corners_px=uv.tolist(), corners_camera_mm=xyz.tolist(),
        width_mm=math.dist(xyz[0], xyz[1]), height_mm=math.dist(xyz[0], xyz[3]),
        angle_deg=math.degrees(math.atan2(dy, dx)), tilt_deg=math.degrees(math.acos(-normal[2])),
        normal_camera=normal.tolist(), depth_mm=float(np.median(depth[on_face])),
        step_mm=float(np.median(step[on_face])), relief_mm=float(high-low),
        coverage_pct=float(100*coverage),
    )


def base_hint(result, pose, calibration):
    """Express the observed face in the robot base, never as flange targets or a new UCS."""
    if calibration is None:
        raise ValueError("Нет привязки Ferret. Нужны hand_eye.json и color_depth.json")
    try:
        p = np.asarray(pose, dtype=float)
        he, cd = np.asarray(calibration, dtype=float)
        corners = np.asarray(result["corners_camera_mm"], dtype=float)
        normal = np.asarray(result["normal_camera"], dtype=float)
    except (TypeError, KeyError, ValueError, OverflowError) as exc:
        raise ValueError("Не хватает данных кадра, позы или привязки Ferret") from exc
    if p.shape != (6,) or not np.isfinite(p).all():
        raise ValueError("Нет корректной позы фланца для этого снимка")
    for transform in (he, cd):
        if (transform.shape != (4, 4) or not np.isfinite(transform).all()
                or not np.allclose(transform[3], [0, 0, 0, 1], atol=1e-7, rtol=0)
                or not np.allclose(transform[:3, :3].T @ transform[:3, :3], np.eye(3), atol=1e-4)
                or np.linalg.det(transform[:3, :3]) < .999):
            raise ValueError("Некорректная матрица привязки Ferret")
    if (corners.shape != (4, 3) or normal.shape != (3,) or not np.isfinite(corners).all()
            or np.min(corners[:, 2]) <= 0 or not np.isfinite(normal).all() or normal[2] >= 0
            or not math.isclose(math.hypot(*normal), 1., abs_tol=1e-4)):
        raise ValueError("Некорректная геометрия снимка Ferret")
    edges = np.roll(corners, -1, axis=0) - corners
    lengths = np.linalg.norm(edges, axis=1)
    if lengths.min() < 1 or not np.allclose(edges[:2], -edges[2:], atol=.01):
        raise ValueError("Не удалось восстановить стороны прямоугольника")
    directions = edges / lengths[:, None]
    if (abs(directions[0] @ directions[1]) > .001
            or not np.allclose(np.cross(*directions[:2]), normal, atol=.001)):
        raise ValueError("Углы и нормаль снимка не согласуются")

    flange = np.eye(4)
    flange[:3, :3], flange[:3, 3] = rot(*p[3:]), p[:3]
    transform = flange @ he @ cd
    rotation = transform[:3, :3]
    base = corners @ rotation.T + transform[:3, 3]
    if not np.isfinite(base).all():
        raise ValueError("Не удалось вычислить координаты заготовки")
    z = rotation @ normal
    z /= np.linalg.norm(z)
    inclination = math.degrees(math.acos(float(z[2])))
    if inclination > 165:
        raise ValueError("Поверхность обращена вниз. Проверьте позу и привязку камеры")
    kind = "table" if inclination <= 15 else "wall" if abs(inclination-90) <= 15 else "inclined"

    # Same reference axes as Machine._part_axes, using the observed normal instead of the tool.
    if abs(z[2]) < math.cos(math.radians(45)):
        reference = "wall"
        x = np.cross([0., 0., 1.], z)
    else:
        reference = "table"
        x = np.array([1., 0., 0.]) - z*z[0]
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    directions = directions @ rotation.T
    i = int(np.argmax(directions @ x))
    order = np.roll(np.arange(4), -i)
    return dict(kind=kind, reference=reference, inclination_deg=inclination,
                angle_deg=math.degrees(math.atan2(directions[i] @ y, directions[i] @ x)),
                width_mm=float(lengths[i]), height_mm=float(lengths[(i+1) % 4]),
                normal_base=z.tolist(), corner_indices=order.tolist(), corners_base_mm=base[order].tolist())


def demo_shot():
    """Deterministic A4 landscape blank. Intersect camera rays with two inclined planes."""
    k = Intrinsics(1280, 800, 956., 956., 643.5, 395.6)
    v, u = np.ogrid[:k.height, :k.width]
    x, y = (u-k.cx)/k.fx, (v-k.cy)/k.fy
    factor = 1 - .04*x + .03*y
    z = 300 / factor
    theta = math.radians(4)
    a, b = math.cos(theta), math.sin(theta)
    s, t = z*(a*x + b*y), z*(-b*x + a*y)
    inside = (np.abs(s) <= 148.5) & (np.abs(t) <= 105)
    rng = np.random.default_rng(16)
    wave = .32*np.sin(s/28)*np.cos(t/45)
    depth = np.where(inside, z + wave, 315 / factor)
    depth += rng.normal(0, .07, depth.shape)
    depth[rng.random(depth.shape) < .002] = 0.
    ir = np.where(inside, 166 + 9*np.sin(t*.8 + np.cos(s/27)) + wave*32, 57.)
    ir += rng.normal(0, 3., ir.shape)
    return Shot(depth.astype(np.float32), k, np.eye(4), _preview(depth, ir), info="Модель А4")
