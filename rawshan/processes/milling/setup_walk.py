"""Operator-confirmed UCS and optional height grid, sharing the guarded surface walk."""
import math

import numpy as np

from rawshan.processes.milling import check as C, ucs as U, wrist
from rawshan.processes.milling.guided import Guide, TRANSFER, WAIT_Z, itinerary
from rawshan.processes.milling.surface import MAX_Z, Survey


class SetupGuide(Guide):
    ORDER = (2, 4, 3)  # around the perimeter, ending beside the first row of the grid

    def __init__(self, m, kind, size, clearance):
        if kind not in ("wall", "table") or type(size) is not int or size not in (0, 3, 5):
            raise RuntimeError("Выберите стену или пол и способ измерения")
        if clearance is None or not TRANSFER <= clearance <= 80:
            raise RuntimeError("Высота перехода должна быть от 20 до 80 мм")
        if not m.tool_axis_verified:
            raise RuntimeError("Сначала снимите три точки вручную и нажмите «Посчитать UCS»")
        self.axis = m.tool_axis
        self.clearance = float(clearance)
        self.size = size
        pose = self._initial_pose(m)
        wrist.require_start(m.arm.read_joint_pose(), m.limits, guided=True)
        self.axes = m._part_axes(pose)
        rot = self.axes["rot"]
        z = rot[:, 2]
        if (not np.isfinite(rot).all() or self.axes["kind"] != kind or
                (kind == "wall" and abs(z[2]) > math.sin(math.radians(5))) or
                (kind == "table" and z[2] < math.cos(math.radians(5)))):
            raise RuntimeError("Положение фрезы не соответствует выбору стены или пола. Проверьте угол и ось")
        if kind == "wall" and z[:2] @ np.asarray(pose[:2]) >= 0:
            raise RuntimeError("Ось +Z стены направлена от робота. Проверьте ориентацию фрезы")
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
            stops += itinerary(self._survey(prog, digest, corners), self.clearance)
        self._init_route(stops, pose, [*pose[:3], *U.rpy(rot)], digest)
        self.in_grid = False
        self.current = self.start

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

    def _record(self, m, pose, p):
        if self.in_grid:
            return super()._record(m, pose, p)
        if abs(p[2]) > MAX_Z:
            raise RuntimeError("Проверьте касание. Отклонение от плоскости больше 6 мм")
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
            m.ucs_tool()
            if m.tool_to_part_deg > 2 or abs(m.twist.z4) > MAX_Z:
                raise RuntimeError("Проверьте наклон детали и перепад высот. Повторите настройку вручную")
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
            m.msg("UCS готова. Проверьте траекторию до запуска")
            return
        corners = [U.to_ucs(m.ucs, p) for p in m.points]
        survey = self._survey(prog, digest, corners)
        if itinerary(survey, self.clearance) != self.stops[self.index:]:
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

    def snapshot(self):
        return dict(super().snapshot(), setup=dict(
            kind=self.axes["kind"], extent=self.extent, size=self.size, order=self.ORDER,
            xyz=self.current, axes=self.axes["rot"].round(5).tolist(), grid=self.in_grid,
            program=self.program, digest=self.digest))
