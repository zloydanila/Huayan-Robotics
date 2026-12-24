"""Operator-confirmed UCS and optional height grid, sharing the guarded surface walk."""
import math

import numpy as np

from rawshan.processes.milling import check as C, ucs as U, wrist
from rawshan.processes.milling.guided import Guide, TRANSFER, WAIT_Z, itinerary
from rawshan.processes.milling.surface import MAX_Z, Survey


MAX_AXIS_DEG = 5.
MAX_TOUCH_DEG = 2.
TURNS = (0, 90, 180, 270)


def orient(axes, turn):
    """Turn the two in-plane axes together. Never change which side is clear."""
    if type(turn) is not int or turn not in TURNS:
        raise RuntimeError("Выберите направление осей и пересчитайте маршрут")
    x, y, z = axes["rot"].T
    a, b = ((x, y), (y, -x), (-x, -y), (-y, x))[turn // 90]
    return dict(axes, rot=np.column_stack([a, b, z]), turn=turn)


def setup_axes(m, pose, kind, turn):
    """Use one frame for the stationary jog preview and the planned setup route."""
    axes = orient(m._part_axes(pose), turn)
    rot = axes["rot"]
    z = rot[:, 2]
    if not np.isfinite(rot).all():
        raise RuntimeError("Проверьте ось фрезы и позу первой точки")
    vertical = math.degrees(math.acos(float(np.clip(z[2], -1, 1))))
    deviation = abs(vertical - 90) if kind == "wall" else vertical
    limit = MAX_TOUCH_DEG if kind == "level" else MAX_AXIS_DEG
    if axes["kind"] != ("table" if kind == "level" else kind) or deviation > limit + 1e-8:
        ref = "горизонтали" if kind == "wall" else "вертикали вниз"
        raise RuntimeError(f"Ось фрезы отклонена от {ref} на {deviation:.2f}° (допуск {limit:g}°). "
                           "Сверьте выбор поверхности, ориентацию и ось по трём ручным касаниям")
    if kind == "wall" and z[:2] @ np.asarray(pose[:2]) >= 0:
        raise RuntimeError("Ось +Z стены направлена от робота. Проверьте ориентацию фрезы")
    # Only an explicitly selected fixture parallel to base XY uses the base normal.
    # Keep the actual cutter axis for the independent touch checks.
    normal = z.copy()
    if kind == "level":
        axes = orient(dict(axes, rot=np.eye(3), level=True), turn)
    return axes, normal


class SetupGuide(Guide):
    recheck_setup_pose = True
    ORDER = (2, 4, 3)  # around the perimeter, ending beside the first row of the grid

    def __init__(self, m, kind, size, clearance, turn=0, grid_wait=12):
        if kind not in ("wall", "table", "level") or type(size) is not int or size not in (0, 3, 5):
            raise RuntimeError("Выберите стену или пол и способ измерения")
        if clearance is None or not TRANSFER <= clearance <= 80:
            raise RuntimeError("Высота перехода должна быть от 20 до 80 мм")
        if not m.tool_axis_verified:
            raise RuntimeError("Сначала снимите три точки вручную и нажмите «Посчитать UCS»")
        if type(grid_wait) is not int or grid_wait not in (9, 12) or (not size and grid_wait != WAIT_Z):
            raise RuntimeError("Выберите высоту ожидания для сетки Z")
        self.grid_wait = grid_wait
        self.surface_kind = kind
        self.axis = m.tool_axis
        self.clearance = float(clearance)
        self.size = size
        pose = self._initial_pose(m)
        wrist.require_start(m.arm.read_joint_pose(), m.limits, guided=True)
        self.axes, self.tool_normal = setup_axes(m, pose, kind, turn)
        rot = self.axes["rot"]
        t = m.ucs_targets()
        if not t["ok"]:
            raise RuntimeError(t["reason"])
        self.extent = t["size"]
        if min(self.extent) < 20:
            raise RuntimeError("Для автоматической UCS нужны стороны от 20 мм. Снимите точки вручную")
        self.program = m.program
        prog, digest = m._parse()
        if digest != t["digest"]:
            raise RuntimeError("Файл изменился. Пересчитайте маршрут")
        lo, _ = prog.bounds("cut") or prog.bounds()
        if min(lo[:2]) < 0 or not np.isfinite(self.extent).all():
            raise RuntimeError("Проверьте размеры и ноль в левом нижнем углу")
        stops = [("contact", [*t["pts"][n], WAIT_Z]) for n in self.ORDER]
        if size:
            corners = [[0., 0., 0.]] + [[*t["pts"][n], 0.] for n in (2, 3, 4)]
            stops += self._grid_route(self._survey(prog, digest, corners))
        self._init_route(stops, pose, [*pose[:3], *U.rpy(rot)], digest)
        self.in_grid = False
        self.current = self.start
        self.contact_issue = ""

    @staticmethod
    def _initial_pose(m):
        # A previous part may have a completely different orientation.
        C.require_frame(m.arm)
        if not m.arm.is_motion_done():
            raise RuntimeError("Дождитесь остановки руки")
        pose = m._read_pose()
        if not np.isfinite(pose).all():
            raise RuntimeError("Некорректная поза касания")
        return pose

    def _stationary(self, m):
        if self.active:
            return super()._stationary(m)
        pose = self._initial_pose(m)
        C.require_orientation(pose, self.rpy)
        if math.dist(pose[:3], self.expected[:3]) > .04 or m.tool_axis != self.axis or not m.tool_axis_verified:
            raise RuntimeError("Поза или ось изменилась. Снова подтвердите первую точку")
        return pose

    def _survey(self, prog, digest, corners):
        return Survey("precise", self.size, prog, digest, [0., 0., 0.], corners, setup_extent=self.extent)

    def _grid_route(self, survey):
        return [(kind, [x, y, self.grid_wait])
                for kind, (x, y, _) in itinerary(survey, self.clearance)]

    def _begin(self, m, pose):
        if self.program != m.program:
            raise RuntimeError("Программа изменилась. Пересчитайте маршрут")
        m._invalidate_ucs()
        m.surface_method = "precise" if self.size else "fast"
        m.guide = self
        m.points, m.point_poses = [None] * 4, [None] * 4
        m.part_axes = self.axes
        m._record_point(1, pose)
        self.expected = tuple(pose)
        self.frame[:3] = pose[:3]
        self.tol = .04

    def _advance(self, m):
        if self.in_grid:
            return super()._advance(m)
        if self.index == len(self.ORDER):
            # Leave the part along the original normal before changing coordinate systems.
            self._travel(m, None, "build")
        else:
            self._travel(m, self.stops[self.index][1], "contact")

    def _contact(self, m):
        if self.in_grid:
            return super()._contact(m)
        return self.stops[self.index][1][:2], .2

    def _leveled(self, m):
        """Фреза выставлена по снимку камеры («Параллельно поверхности»): наклон листа известен без касаний, и перепад
        в углах -- это неровность, а не наклон фрезы."""
        s = m.surface_normal
        return s is not None and math.degrees(math.acos(float(np.clip(
            np.asarray(s["normal"], float) @ self.tool_normal, -1, 1)))) <= MAX_TOUCH_DEG

    def _uneven(self, m):
        """Плоскость касаний 1-2-3 наклонена к фрезе или угол 4 вне её больше допуска, а по снимку фреза стоит верно."""
        if not self._leveled(m):
            return False
        p1, p2, p3, p4 = (np.asarray(p) for p in m.points)
        n = np.cross(p2 - p1, p3 - p1)
        n = n / max(np.linalg.norm(n), 1e-9)
        return (math.degrees(math.acos(float(np.clip(n @ self.tool_normal, -1, 1)))) > MAX_TOUCH_DEG or
                abs(float((p4 - p1) @ n)) > MAX_Z)

    def _contact_issue(self, m, pose):
        # Same rounded contact coordinates as Machine._record_point. Check while
        # still waiting, before committing the touch or releasing the next move.
        n = self.ORDER[self.index]
        if n == 4 or self._leveled(m):     # неровный лист: высоту каждого угла всё равно держит предел MAX_Z
            return ""
        p1 = np.asarray(m.points[0])
        last = np.round(m._tip(pose), 3) - p1
        z = self.tool_normal
        if n == 2:
            dz = float(last @ z)
            angle = math.degrees(math.asin(min(1., abs(dz) / max(np.linalg.norm(last), 1e-9))))
            detail = f"1 → 2, ΔZ {dz:+.2f} мм, наклон минимум {angle:.2f}°"
        else:
            edge = np.asarray(m.points[1]) - p1
            normal = np.cross(edge, last)
            normal /= max(np.linalg.norm(normal), 1e-9)
            angle = math.degrees(math.acos(float(np.clip(normal @ z, -1, 1))))
            z4 = float((np.asarray(m.points[3]) - p1) @ normal)
            if abs(z4) > MAX_Z:
                return f"Угол 4 на {z4:+.2f} мм от плоскости 1–2–3 (допуск ±{MAX_Z:g} мм). Проверьте касания"
            detail = f"1–2–3, наклон {angle:.2f}°, ΔZ 2 {edge@z:+.2f}, 3 {last@z:+.2f} мм"
        if angle > MAX_TOUCH_DEG:
            return f"{detail} (допуск {MAX_TOUCH_DEG:g}°). При реальном касании остановите обход и нажмите «Параллельно поверхности»"
        return ""

    def _record(self, m, pose, p):
        if self.in_grid:
            return super()._record(m, pose, p)
        if abs(p[2]) > MAX_Z:
            raise RuntimeError("Проверьте касание. Отклонение от плоскости больше 6 мм")
        issue = self._contact_issue(m, pose)
        if issue:
            raise RuntimeError(issue)
        n = self.ORDER[self.index]
        if n == 3:
            # Until the last retract is verified, no other page should see a complete set.
            self.last_contact = tuple(pose)
        else:
            m._record_point(n, pose)

    def _arrive(self, m):
        if self.kind != "build":
            return super()._arrive(m)
        self._stationary(m)
        try:
            prog, digest = m._parse()
            if digest != self.digest:
                raise RuntimeError("Программа изменилась. Повторите настройку")
            m._record_point(3, self.last_contact)
            uneven = self._uneven(m)
            if uneven:
                m.ucs_uneven("precise" if self.size else "scan")
            else:
                m.ucs_tool()
            if not uneven and (m.tool_to_part_deg > MAX_TOUCH_DEG or abs(m.twist.z4) > MAX_Z):
                raise RuntimeError(f"Наклон фрезы {m.tool_to_part_deg:.3f}° (до {MAX_TOUCH_DEG:g}°), "
                                   f"перепад угла 4 {m.twist.z4:+.2f} мм (до ±{MAX_Z:g} мм). Проверьте касания")
            m._check_cut_area(prog)
        except RuntimeError:
            m.points[2] = m.point_poses[2] = None
            m._invalidate_ucs()
            raise
        finally:
            # ucs_tool invalidates the previous map and clears the guide.
            m.guide = self
        if not self.size:
            m.guide = None
            m.msg("UCS готова. " + ("Лист неровный: до запуска нужна карта Z" if uneven else
                                    "Проверьте траекторию до запуска"))
            return
        corners = [U.to_ucs(m.ucs, p) for p in m.points]
        survey = self._survey(prog, digest, corners)
        if self._grid_route(survey) != self.stops[self.index:]:
            raise RuntimeError("Углы не совпали с узлами. Рассчитайте сетку заново на вкладке «Поверхность Z»")
        m.survey = survey
        self.frame = m.ucs
        self.in_grid = True
        self._advance(m)

    def tick(self, m):
        if m.ucs_targets().get("digest") != self.digest:
            raise RuntimeError("Файл программы изменён. Обход отменён")
        super().tick(m)
        self.current = U.to_ucs(self.frame, m.pose[:3])
        self.contact_issue = ""
        if self.phase == "wait" and not self.in_grid and abs(self.current[2]) <= MAX_Z:
            self.contact_issue = self._contact_issue(m, m.pose)

    def snapshot(self):
        return dict(super().snapshot(), setup=dict(
            kind=self.surface_kind, turn=self.axes["turn"], contact_issue=self.contact_issue,
            grid_wait=self.grid_wait,
            extent=self.extent, size=self.size, order=self.ORDER,
            xyz=self.current, axes=self.axes["rot"].round(5).tolist(), grid=self.in_grid,
            program=self.program, digest=self.digest))
