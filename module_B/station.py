"""Automatic sorting on top of the manual MotionCore controller."""
from math import dist
from time import monotonic

from automatic import DROP_TOLERANCE, PickPlace, check_top_pick
from controller import Cell
from motioncore import OBJECTS, PYRAMID_TOP
from sorting import Sorting
from storage import LABELS, timestamp


AUTO_PHASES = ("auto", "auto_waiting", "auto_paused", "auto_full")
DEMO_BODY = dict(zip("ABCR", (*OBJECTS, OBJECTS[0])))
CATEGORY = {"A": "А", "B": "Б", "C": "В", "R": "Брак"}


class SortingCell(Cell):
    def __init__(self, results):
        super().__init__(results)
        self.sort = Sorting(self.log.base)
        self.transfer = None
        self.full = None
        self.operation = "Ожидание запуска"
        self.demo_origins = {}

    def reset_cycle(self, message):
        self.transfer = None
        self.full = None
        self.operation = message

    def emergency(self, reason):
        self.reset_cycle(reason)
        super().emergency(reason)

    def disconnect(self, reason):
        self.reset_cycle("Связь прервана")
        super().disconnect(reason)

    def finish_cycle(self):
        self.reset_cycle("Возврат на старт")
        self.log.event("Очередь завершена. Возврат на старт")
        self.home(False)

    def plan_next(self):
        if not self.sort.queue:
            self.finish_cycle()
            return
        code = self.sort.queue[0]
        slot = self.sort.target()
        if slot is None:
            self.halt()
            self.mc.mode(self.mc.commands.GOTO_PAUSE_E)
            self.phase, self.full = "auto_full", code
            self.operation = f"Замените тару категории {CATEGORY[code]}"
            self.log.event(self.operation)
            return
        points = self.sort.points
        for key in ("via", slot):
            if key not in points:
                raise ValueError(f"Сначала запомните точку {key}")
        objects = self.data["objects"]
        if self.sort.source == "common":
            source = points.get("pick")
            available = [name for name in OBJECTS if name in objects]
            if not source or not available:
                raise ValueError("Для общей подачи нужны точка pick и телеметрия деталей")
            x, y, z = source["tcp"][:3]
            expected = source.get("object_center", (x, y, z - .060))
            body = min(available, key=lambda name: dist(objects[name], expected))
            if dist(objects[body], expected) > DROP_TOLERANCE:
                waiting = f"Ожидание подачи детали · {CATEGORY[code]}"
                if self.operation != waiting:
                    self.halt()
                    self.mc.mode(self.mc.commands.GOTO_PAUSE_E)
                    self.log.event(waiting)
                    self.phase, self.operation = "auto_waiting", waiting
                return
        else:
            body = self.sort.demo_a if code == "A" else DEMO_BODY[code]
            key = "pick_top" if body == PYRAMID_TOP else "pick_" + ("A" if code == "R" else code)
            source = points.get(key)
            if body not in objects:
                raise ValueError("В сцене отсутствует деталь " + body)
            if body in self.demo_origins and dist(objects[body], self.demo_origins[body]) > .025:
                raise ValueError("Верните демонстрационную деталь на её исходное место")
        self.body, self.slot, self.code = body, slot, code
        self.origin = list(objects[body])
        self.start_time, self.start_stamp = monotonic(), timestamp()
        self.transfer = PickPlace(self.mc, self.data, body, source, points[slot], points["via"], self.log.event)
        self.full = None
        self.phase = "auto"
        self.operation = self.transfer.operation

    def start_auto(self):
        if self.phase == "auto_paused":
            if self.transfer:
                self.transfer.resume(self.data)
                self.phase, self.operation = "auto", self.transfer.operation
            else:
                self.plan_next()
            self.log.event("Автоматический цикл продолжен")
            return
        if not self.sort.queue:
            self.log.event("Список для перемещения объектов пуст")
            raise ValueError("Список для перемещения объектов пуст")
        self.require("manual", "ready")
        self.data = self.mc.snapshot()
        if self.jog or self.grip_request or self.data["grip"]:
            raise ValueError("Завершите ручное движение и дождитесь открытия схвата")
        self.halt()
        self.plan_next()
        self.log.event("Робот начал выполнение программы")

    def tick(self):
        old_data, old_phase = self.data, self.phase
        super().tick()
        if old_phase == "home" and self.phase == "ready" and self.operation == "Возврат на старт":
            self.operation = "Программа завершена"
            self.log.event("Робот закончил выполнение программы")
        if self.phase not in ("auto", "auto_waiting") or self.data is old_data:
            return
        try:
            if not self.transfer:
                self.plan_next()
                return
            done = self.transfer.tick(self.data, monotonic())
            self.operation = self.transfer.operation
            if self.transfer.placed and self.sort.queue and self.slot is not None:
                target = self.sort.complete()
                if self.sort.source == "demo":
                    self.demo_origins[self.body] = self.origin
                label = LABELS[self.body]
                target = "Сброс брака" if self.code == "R" else target
                self.log.record([self.start_stamp, timestamp(), round(monotonic()-self.start_time, 2),
                                 label, "Брак" if self.code == "R" else "Норма", target, self.transfer.distance_mm])
                self.log.event(f"Объект категории {CATEGORY[self.code]} перемещён в ячейку {target}")
                self.slot = None
            if done:
                self.transfer = None
        except (ValueError, RuntimeError) as exc:
            self.emergency(str(exc))

    def command(self, name, p):
        if name == "queue_add":
            self.sort.add(p["category"])
        elif name == "queue_remove":
            if self.transfer and self.slot is not None and len(self.sort.queue) == 1:
                raise ValueError("Этот объект уже в работе")
            self.sort.remove_last()
        elif name == "queue_clear":
            if self.transfer and self.slot is not None:
                del self.sort.queue[1:]
                self.log.event("Список очищен. Завершаем текущий перенос")
            else:
                self.sort.clear()
            if self.phase == "auto_paused" and self.transfer is None:
                self.finish_cycle()
        elif name == "auto_empty":
            code = p["category"]
            if self.phase in AUTO_PHASES and (self.phase != "auto_full" or code != self.full):
                raise ValueError("Тару можно заменить при остановке на её переполнении")
            self.sort.empty_bin(code)
            self.log.event("Тара заменена · " + CATEGORY[code])
            if self.phase == "auto_full":
                self.full = None
                self.phase = "auto"
        elif name in ("auto_load", "auto_save", "auto_teach", "auto_mode", "auto_demo_a"):
            if self.phase in AUTO_PHASES or self.phase in ("home", "stopping"):
                raise ValueError("Дождитесь окончания программы")
            if name == "auto_mode":
                self.sort.set_source(p["mode"])
            elif name == "auto_demo_a":
                self.sort.set_demo_a(p["body"])
            elif name == "auto_teach":
                self.require("ready", "manual")
                if self.jog or self.grip_request:
                    raise ValueError("Сначала остановите ручное движение")
                sample = self.mc.snapshot()
                point = p["point"]
                center = None
                if point in ("pick", "pick_top", "pick_A", "pick_B", "pick_C"):
                    ref_body = PYRAMID_TOP if point == "pick_top" else DEMO_BODY["A" if point == "pick" else point[-1]]
                    center = sample["objects"].get(ref_body)
                    if center is None:
                        raise ValueError("Для обучения точки захвата нужна эталонная деталь в сцене")
                    if point == "pick_top":
                        if sample["grip"]:
                            raise ValueError("Откройте схват перед обучением точки захвата верхнего куба")
                        check_top_pick(sample["tcp"], center)
                self.sort.teach(point, sample["tcp"], sample["joints"], center)
                self.log.event("Запомнена точка " + p["point"])
            else:
                if name == "auto_load":
                    path = self.sort.load(p["path"])
                    self.demo_origins.clear()
                    message = "Сессия загружена"
                else:
                    path = self.sort.save(p["path"])
                    message = "Сессия сохранена"
                relative = path.relative_to(self.sort.base.resolve()).as_posix()
                self.log.event(message + " · " + relative)
                return relative
        elif name == "auto_start":
            return self.start_auto()
        elif name == "pause" and self.phase in ("auto", "auto_waiting"):
            if self.transfer:
                self.transfer.pause()
            else:
                self.halt()
                self.mc.mode(self.mc.commands.GOTO_PAUSE_E)
            self.phase, self.operation = "auto_paused", "Пауза оператора"
            self.log.event(self.operation)
        elif self.phase in AUTO_PHASES and name not in ("estop", "save"):
            raise ValueError("Ручное управление заблокировано во время автоматического цикла")
        else:
            return super().command(name, p)
        if self.phase == "auto_full" and not self.sort.queue:
            self.finish_cycle()

    def view(self):
        state = super().view()
        state["auto"] = {"queue": list(self.sort.queue), "counts": dict(self.sort.counts),
                         "mode": self.sort.source, "demo_a": self.sort.demo_a, "points": list(self.sort.points),
                         "operation": self.operation, "full": self.full,
                         "active": self.phase in AUTO_PHASES}
        return state
