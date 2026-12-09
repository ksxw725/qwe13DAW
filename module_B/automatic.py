"""One pick-and-place cycle in the MotionCore training scene (metres and radians)."""
from math import cos, dist, hypot, isfinite, radians
from time import monotonic

from motioncore import ARM, PYRAMID_TOP


CLEARANCE = 0.075
TOP_CLEARANCE = 0.035
POSITION_TOLERANCE = 0.003
DROP_TOLERANCE = 0.030
SPEED = 0.065


def vector(values, size):
    if len(values) != size or not all(isfinite(x) for x in values):
        raise ValueError("Некорректные координаты в телеметрии или сохранённой точке")
    return tuple(values)


def above(point, clearance):
    return point[0], point[1], point[2] + clearance


def check_down(tcp):
    # The simulator's raw pose uses [X,Y,Z,Rz,Ry,Rx] (yaw, pitch, roll).
    if cos(tcp[5]) * cos(tcp[4]) > -cos(radians(15)):
        raise ValueError("Разверните инструмент вниз как в стартовой позе и проверьте обучение точек")


def check_top_pick(tcp, center):
    """The calibrated contact on the pyramid cube is offset from its body centre."""
    tcp = vector(tcp, 6)
    check_down(tcp)
    x, y, z = vector(center, 3)
    error = dist(tcp[:3], (x + .028, y, z + .051))
    if error > .025:
        raise ValueError(f"Точка захвата верхнего куба отклонена от места контакта на {error * 1000:.0f} мм "
                         "(допуск 25 мм). Подведите открытый схват к верхнему кубу "
                         "или загрузите pyramid-A1.txt.")


def passes_base(start, end):
    """Minimum XY distance along the straight TCP path, in the base frame."""
    dx, dy = end[0] - start[0], end[1] - start[1]
    length_sq = dx * dx + dy * dy
    t = max(0, min(1, -(start[0] * dx + start[1] * dy) / length_sq)) if length_sq else 0
    return hypot(start[0] + t * dx, start[1] + t * dy) < 0.12


class PickPlace:
    """tick() advances one step from fresh telemetry. Only the server commands drives."""
    def __init__(self, mc, snapshot, body, source, destination, via, log):
        self.mc, self.body, self.log = mc, body, log
        self.origin = self._body_pose(snapshot)
        if snapshot["grip"]:
            raise ValueError("Перед стартом откройте схват и освободите его от детали")
        if not destination or not via:
            raise ValueError("Обучите точку укладки и высокую точку обхода основания")
        initial_pose = vector(snapshot["tcp"], 6)
        check_down(initial_pose)
        tcp = initial_pose[:3]
        if source is None:
            # Standard training bodies have a half-height/radius of 60 mm.
            pick = (*self.origin[:2], self.origin[2] + 0.060)
            self.pick_center = self.origin
        else:
            contact_pose = vector(source["tcp"], 6)
            pick = contact_pose[:3]
            expected_center = self.origin if body == PYRAMID_TOP else (*pick[:2], pick[2] - 0.060)
            self.pick_center = vector(source.get("object_center", expected_center), 3)
            if body == PYRAMID_TOP:
                check_top_pick(contact_pose, self.pick_center)
            else:
                check_down(contact_pose)
            if dist(self.origin, self.pick_center) > DROP_TOLERANCE:
                raise ValueError("Подайте выбранную деталь в обученную точку захвата")
        drop_pose, via_pose = vector(destination["tcp"], 6), vector(via["tcp"], 6)
        check_down(drop_pose)
        check_down(via_pose)
        drop, via_tcp = drop_pose[:3], via_pose[:3]
        via_joints = vector(via["joints"], 6)
        self.clearance = TOP_CLEARANCE if body == PYRAMID_TOP else CLEARANCE
        pick_above = above(pick, self.clearance)
        drop_above = above(drop, self.clearance)
        start_above = (tcp[0], tcp[1], max(tcp[2], pick_above[2]))
        minimum_height = max(pick[2], drop[2]) + 0.04
        if via_tcp[2] < minimum_height:
            raise ValueError(f"Высота обхода {via_tcp[2] * 1000:.1f} мм, требуется минимум "
                             f"{minimum_height * 1000:.1f} мм. Высота захвата {pick[2] * 1000:.1f} мм, "
                             f"укладки {drop[2] * 1000:.1f} мм. Проверьте калибровку маршрута.")
        approach = [("linear", "Подъём перед подходом", start_above)]
        if passes_base(start_above, pick_above):
            if passes_base(via_tcp, pick_above):
                raise ValueError("Путь от точки обхода к детали проходит у основания. Измените точку обхода")
            approach.append(("joint", "Обход основания перед захватом", via_joints))
        if passes_base(via_tcp, drop_above):
            raise ValueError("Путь от точки обхода к ячейке проходит у основания. Измените точку обхода")
        if dist(pick, drop) < DROP_TOLERANCE * 2:
            raise ValueError("Точки захвата и укладки слишком близко друг к другу")

        self.destination = drop
        self.via_tcp = via_tcp
        self.via_joints = via_joints
        self.drop_center = None
        self.distance_mm = 0.0
        self.placed = False
        self.steps = approach + [
            ("linear", "Подход над деталью", pick_above),
            ("linear", "Подвод к детали", pick),
            ("grip", "Захват детали", True),
            ("linear", "Подъём детали", pick_above),
            ("check_lift", "Проверка захвата", None),
            ("joint", "Обход основания с деталью", via_joints),
            ("linear", "Подход над ячейкой", drop_above),
            ("linear", "Опускание в ячейку", drop),
            ("check_drop", "Проверка детали перед укладкой", None),
            ("grip", "Открытие схвата", False),
            ("linear", "Отход от уложенной детали", drop_above),
            ("check_slot", "Проверка укладки", None),
            ("joint", "Обратный обход основания", via_joints),
            ("joint", "Возврат к точке подхода", None),
        ]
        self.index = 0
        self.started = None
        self.paused = False
        self.carrying = False
        self.best_error = float("inf")
        self.last_progress = 0.0

    @property
    def operation(self):
        return self.steps[self.index][1] if self.index < len(self.steps) else "Перенос завершён"

    def _body_pose(self, data):
        if self.body not in data["objects"]:
            raise ValueError("Выбранная деталь отсутствует в телеметрии симулятора")
        return vector(data["objects"][self.body], 3)

    def pause(self):
        self.mc.zero()
        self.mc.mode(self.mc.commands.GOTO_PAUSE_E)
        self.paused = True

    def resume(self, snapshot):
        if snapshot["state"] != self.mc.states.ENGAGED_S.value:
            raise ValueError("Для продолжения должны быть включены приводы")
        self.started = None  # Reissue the mode, target or grip command after a pause.
        self.paused = False

    def _enter(self, kind, target, now):
        self.started, self.last_progress = now, now
        self.best_error = float("inf")
        self.mode_retry = now + 0.25
        if kind == "linear":
            self.mc.write(ARM + "moveInToolFrame", False)
            self.mc.mode(self.mc.commands.GOTO_MANUAL_CART_MODE_E)
        elif kind == "joint":
            self.mc.mode(self.mc.commands.GOTO_SEMI_AUTO_E)
            self.mc.write(ARM + "semiAutoMotionGenerator/maxVel", 0.38)
            self.mc.write(ARM + "semiAutoMotionGenerator/maxAcc", 0.65)
            self.mc.write(ARM + "semiAutoMotionGenerator/target", list(target))
        elif kind == "grip":
            self.mc.set_grip(target)

    def _mode_ready(self, actual, expected, command, now):
        if actual == expected.value:
            return True
        self._progress(float("inf"), now)
        modes = self.mc.modes
        idle = (modes.PAUSE_M.value, modes.MANUAL_JOINT_MODE_M.value,
                modes.MANUAL_CART_MODE_M.value, modes.SEMI_AUTO_M.value)
        if actual in idle and now >= self.mode_retry:
            self.mc.mode(command)
            self.mode_retry = now + 0.25
        return False

    def _progress(self, error, now):
        if error < self.best_error - 0.001:
            self.best_error, self.last_progress = error, now
        if now - self.last_progress > 5:
            raise ValueError("Манипулятор не приближается к точке. Проверьте достижимость траектории")

    def tick(self, snapshot, now=None):
        if self.index >= len(self.steps):
            return True
        if self.paused:
            return False
        now = monotonic() if now is None else now
        kind, label, target = self.steps[self.index]
        actual_pose = vector(snapshot["tcp"], 6)
        tcp = actual_pose[:3]
        obj = self._body_pose(snapshot)
        if snapshot["state"] != self.mc.states.ENGAGED_S.value:
            raise ValueError("Автоматический перенос остановлен: приводы выключены")
        if self.carrying and kind != "grip" and not snapshot["grip"]:
            raise ValueError("Схват открылся во время переноса")
        if self.carrying and self.drop_center is not None:
            expected = tuple(t + o - d for t, o, d in zip(tcp, self.drop_center, self.destination))
            if dist(obj, expected) > 0.15:
                raise ValueError("Деталь перестала следовать за схватом")
        if self.started is None:
            if kind == "grip":
                check_down(actual_pose)
                if target and dist(obj, self.pick_center) > DROP_TOLERANCE:
                    raise ValueError("Перед захватом деталь вышла из точки подачи")
            self._enter(kind, target, now)
            self.log(label)
            return False
        age = now - self.started
        if age > (55 if kind in ("linear", "joint") else 3):
            raise ValueError("Истекло время операции: " + label)

        if kind == "linear":
            if not self._mode_ready(snapshot["mode"], self.mc.modes.MANUAL_CART_MODE_M,
                                    self.mc.commands.GOTO_MANUAL_CART_MODE_E, now):
                return False
            delta = [goal - actual for goal, actual in zip(target, tcp)]
            error = dist(tcp, target)
            if error > POSITION_TOLERANCE:
                self._progress(error, now)
                gain = min(1.6, SPEED / error)
                self.mc.write(ARM + "hostInToolVelocity", [d * gain for d in delta] + [0.] * 3)
                return False
            self.mc.zero()
        elif kind == "joint":
            if not self._mode_ready(snapshot["mode"], self.mc.modes.SEMI_AUTO_M,
                                    self.mc.commands.GOTO_SEMI_AUTO_E, now):
                return False
            joints = vector(snapshot["joints"], 6)
            error = max(abs(a - b) for a, b in zip(joints, target))
            if error > radians(0.5):
                self._progress(error, now)
                self.mc.write(ARM + "activateSemiAuto", True)
                return False
            self.mc.zero()
            if target == self.via_joints and dist(tcp, self.via_tcp) > 0.025:
                raise ValueError("Координаты точки обхода не совпали с обученной позой инструмента")
        elif kind == "grip":
            if snapshot["grip"] != target:
                return False
            self.carrying = target
        elif kind == "check_lift":
            if obj[2] - self.origin[2] < self.clearance / 2:
                raise ValueError("Схват закрылся, но выбранная деталь не поднялась")
            # Calibrate the body centre relative to the TCP on the actual lifted body.
            # Both frames have parallel axes in the standard training scene.
            self.drop_center = tuple(d + o - t for d, o, t in zip(self.destination, obj, tcp))
            self.steps[-1] = ("joint", "Возврат к точке подхода", vector(snapshot["joints"], 6))
        elif kind == "check_drop":
            if dist(obj, self.drop_center) > DROP_TOLERANCE:
                raise ValueError("Деталь не дошла со схватом до нужной ячейки")
        elif kind == "check_slot":
            if age < 0.4:
                return False
            if snapshot["grip"] or dist(obj, self.drop_center) > DROP_TOLERANCE:
                raise ValueError("После отхода схвата деталь не осталась в выбранной ячейке")
            self.distance_mm = round(dist(obj, self.origin) * 1000, 1)
            self.placed = True
        if kind in ("linear", "joint"):
            self.log("Текущая координата рабочего инструмента: " +
                     ", ".join(f"{n:.3f}" for n in tcp) + " м")
        self.index += 1
        self.started = None
        return self.index == len(self.steps)
