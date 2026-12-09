"""Cell state machine. All methods are serialized by the server's controller lock."""
from math import isfinite, radians
from time import monotonic
from pathlib import Path

from motioncore import MotionCore, ARM, TRACK, BELT, HOME
from storage import Journal

ACTIVE = ("ready", "manual")
COLORS = {"off":"blue", "ready":"blue", "manual":"green", "pause":"yellow", "estop":"red",
          "starting":"blue", "reset":"red", "home":"green", "stopping":"green", "disconnected":"off"}
NAMES = {"off":"Выключен", "ready":"Ожидает", "manual":"Ручное управление", "pause":"Пауза",
         "estop":"Аварийная остановка", "starting":"Включение", "reset":"Сброс аварии",
         "home":"Возврат на старт", "stopping":"Выключение", "disconnected":"Нет связи"}

COLORS.update(auto="green", auto_waiting="blue", auto_full="yellow", auto_paused="yellow")
NAMES.update(auto="Автоматический режим", auto_waiting="Ожидание подачи детали",
             auto_full="Ожидание замены тары", auto_paused="Автоматический цикл на паузе")


class Cell:
    def __init__(self, results):
        self.mc = None
        self.data = {}
        self.phase, self.mode = "disconnected", "MoveL"
        self.jog = None
        self.grip_request = None
        self.pending_pause = False
        self.deadline = self.next_read = self.last_tick = 0.
        self.movement = 0
        self.gesture = None
        self.fault = ""
        self.log = Journal(Path(results))
        self.log.event("Робот не подключен")

    def connect(self):
        if self.mc:
            return
        mc = MotionCore()
        try:
            data = mc.snapshot()
            # Attach without adopting a pre-existing running program.
            if data["state"] not in (mc.states.OFF_S.value, mc.states.ESTOP_OFF_S.value):
                raise ValueError("Переведите манипулятор в состояние «Выключен» в штатной панели.")
        except Exception:
            mc.close()
            raise
        self.mc, self.data = mc, data
        self.phase = "off" if data["state"] == mc.states.OFF_S.value else "estop"
        self.fault = ""
        self.log.event("Установлена связь с виртуальной ячейкой MotionCore")

    def disconnect(self, reason):
        if self.mc:
            try:
                self.halt()
            except Exception:
                pass
            try:
                self.mc.close()
            except Exception:
                pass
        self.mc, self.jog = None, None
        self.data = {}
        self.grip_request = None
        self.phase, self.fault = "disconnected", reason
        self.log.event(f"Робот не подключен · {reason}")

    def halt(self):
        self.jog = self.gesture = None
        self.mc.zero()
        self.mc.write(BELT, False)
        self.mc.write(TRACK + "maxVel", 0.)

    def emergency(self, reason):
        self.phase, self.fault = "estop", reason
        self.pending_pause = False
        self.jog = self.gesture = self.grip_request = None
        if self.mc:
            self.mc.state_command(self.mc.events.EMERGENCY_STOP_E)
            self.halt()
            self.mc.write("root/MotionInterpreter/interpreterCommand", self.mc.interpreter.RESET_INTERPRETER_E.value)
        self.log.event("Аварийная остановка системы · " + reason)

    def require(self, *states):
        if self.phase not in states:
            raise ValueError("Команда заблокирована. Состояние: " + NAMES[self.phase])

    def manual_mode(self, name):
        if name not in ("MoveL", "MoveJ"):
            raise ValueError("Неизвестный режим перемещения")
        self.mc.zero()
        self.jog = self.gesture = None
        self.mode = name
        if name == "MoveL":
            self.mc.write(ARM + "moveInToolFrame", False)
        cmd = self.mc.commands
        self.mc.mode(cmd.GOTO_MANUAL_CART_MODE_E if name == "MoveL" else cmd.GOTO_MANUAL_JOINT_MODE_E)

    def home(self, shutdown):
        self.halt()
        self.phase = "stopping" if shutdown else "home"
        self.pending_pause = False
        self.deadline = monotonic() + 60
        self.home_mode_retry = monotonic() + 0.25
        self.mc.write(TRACK + "goalPosition", 0.)
        self.mc.mode(self.mc.commands.GOTO_SEMI_AUTO_E)
        self.mc.write(ARM + "semiAutoMotionGenerator/maxVel", 0.22)
        self.mc.write(ARM + "semiAutoMotionGenerator/maxAcc", 0.45)
        self.mc.write(ARM + "semiAutoMotionGenerator/target", list(HOME))
        self.log.event("Возврат на старт" + (" перед выключением" if shutdown else ""))

    def pause(self):
        self.halt()
        self.mc.mode(self.mc.commands.GOTO_PAUSE_E)
        self.phase = "pause"
        self.pending_pause = False
        self.log.event("Пауза")

    def tick(self):
        if not self.mc:
            return
        now = monotonic()
        dt = min(max(0., now - self.last_tick), .12)
        self.last_tick = now
        if now >= self.next_read:
            self.data = self.mc.snapshot()
            self.next_read = now + (.04 if self.phase == "auto" else .10)
            if self.grip_request:
                close, expiry = self.grip_request
                if self.data["grip"] == close:
                    self.grip_request = None
                    self.grip_confirmed(close, self.data)
                elif now > expiry:
                    self.grip_request = None
                    self.log.event("Схват не подтвердил команду. Проверьте положение в сцене.")
        s, m = self.data["state"], self.data["mode"]
        st = self.mc.states
        if self.phase not in ("estop", "reset") and s in (st.ESTOP_OFF_S.value, st.TO_ESTOP_T.value, st.FORCEDISENGAGED_S.value):
            self.emergency("Сигнал контроллера MotionCore")
        if self.phase in ACTIVE + ("pause", "home", "auto", "auto_waiting", "auto_paused", "auto_full") and s != st.ENGAGED_S.value:
            self.emergency("Приводы вышли из рабочего состояния")
        if self.phase in ("starting", "reset", "home", "stopping") and now > self.deadline:
            self.emergency("Истекло время ожидания подтверждения контроллера")
        elif self.phase == "starting" and s == st.ENGAGED_S.value:
            self.phase = "ready"
            self.log.event("Робот включен")
            if self.at_home():
                self.log.event("Робот на стартовой позиции")
        elif self.phase == "reset" and s == st.OFF_S.value:
            self.phase, self.fault = "off", ""
            self.log.event("Авария сброшена. Требуется отдельное включение")
        elif self.phase in ("home", "stopping"):
            if self.at_home():
                self.mc.write(ARM + "activateSemiAuto", False)
                if self.phase == "stopping":
                    if s == st.OFF_S.value:
                        self.phase = "off"
                        self.log.event("Робот на стартовой позиции. Робот выключен")
                    elif s == st.ENGAGED_S.value:
                        self.mc.state_command(self.mc.events.GOTO_OFF_E)
                elif self.pending_pause:
                    self.pause()
                else:
                    self.phase = "ready"
                    self.mc.mode(self.mc.commands.GOTO_PAUSE_E)
                    self.log.event("Робот на стартовой позиции")
            elif m == self.mc.modes.SEMI_AUTO_M.value and s == st.ENGAGED_S.value:
                self.mc.write(ARM + "activateSemiAuto", True)
            elif s == st.ENGAGED_S.value and now >= self.home_mode_retry:
                modes = self.mc.modes
                if m in (modes.PAUSE_M.value, modes.MANUAL_JOINT_MODE_M.value, modes.MANUAL_CART_MODE_M.value):
                    self.mc.mode(self.mc.commands.GOTO_SEMI_AUTO_E)
                    self.home_mode_retry = now + 0.25
        if self.jog:
            kind, axis, v, expires = self.jog
            if now >= expires:
                self.stop_jog()
            elif kind == "rail":
                target = min(.5, max(-.5, self.rail_target + v*dt))
                self.mc.write(TRACK + "goalPosition", target)
                self.rail_target = target
            else:
                self.mc.speed(kind, axis, v)

    def at_home(self):
        return max(abs(a-b) for a,b in zip(self.data["joints"], HOME)) <= radians(.45)

    def stop_jog(self):
        if self.jog:
            kind, axis, _, _ = self.jog
            if kind == "rail":
                self.mc.write(TRACK + "maxVel", 0.)
            else:
                self.mc.speed(kind, axis, 0.)
        self.jog = self.gesture = None

    def grip(self, close):
        self.require(*ACTIVE)
        if self.grip_request:
            raise ValueError("Схват выполняет предыдущую команду")
        if self.mc.snapshot()["grip"] == close:
            return
        self.mc.set_grip(close)
        self.grip_request = (close, monotonic()+1.2)

    def grip_confirmed(self, close, after):
        show = ", ".join(f"{v:.4f}" for v in after["tcp"])
        self.log.event(("Схват закрыт" if close else "Схват открыт") + f". Текущая координата рабочего инструмента: ({show})")

    def command(self, name, p):
        if name == "connect":
            return self.connect()
        if name == "save":
            if p.get("kind") not in ("log","stats"):
                raise ValueError("Неизвестный формат")
            self.log.save(p["kind"], str(p.get("path","")))
            self.log.event("Включено автосохранение · " + str(p["path"]))
            return
        if not self.mc:
            raise ValueError("Сначала подключите симулятор")
        if name == "estop":
            return self.emergency("Кнопка оператора")
        if name == "reset":
            self.require("estop")
            self.mc.state_command(self.mc.events.ACKNOWLEDGE_ERROR)
            self.phase, self.deadline = "reset", monotonic()+8
        elif name == "on":
            self.require("off")
            self.halt()
            self.mc.state_command(self.mc.events.GOTO_ENGAGED_E)
            self.phase, self.deadline = "starting", monotonic()+12
        elif name in ("home","off"):
            self.require(*ACTIVE, "pause")
            self.home(name == "off")
        elif name == "pause":
            self.require(*ACTIVE,"home")
            if self.phase == "home":
                self.pending_pause = True
                self.log.event("Пауза после завершения возврата")
            else:
                self.pause()
        elif name == "manual":
            self.require("ready","pause")
            self.manual_mode(self.mode)
            self.phase = "manual"
            self.log.event("Робот в режиме ручного управления")
        elif name == "mode":
            self.require("manual")
            self.manual_mode(p["mode"])
            self.log.event("Режим перемещения · " + self.mode)
        elif name in ("jog","pulse","rail_step"):
            self.require("manual")
            direction, value = int(p["direction"]), float(p["value"])
            if direction not in (-1,1) or not isfinite(value) or value <= 0:
                raise ValueError("Проверьте направление и шаг")
            kind = p["mode"]
            if name == "rail_step":
                if self.jog or value > 50:
                    raise ValueError("Остановите движение и задайте шаг до 50 мм")
                self.mc.write(TRACK+"maxVel", .06)
                self.mc.write(TRACK+"goalPosition", min(.5,max(-.5,self.mc.read(TRACK+"goalPosition")[0]+direction*value/1000)))
                self.log.event(f"Линейное звено · задание {direction*value:+g} мм")
                return
            if self.jog:
                raise ValueError("Уже выполняется перемещение")
            axis = int(p["axis"])
            if kind == "rail":
                if axis != 0 or value > 100:
                    raise ValueError("Предел скорости звена 100 мм/с")
                self.rail_target = self.mc.read(TRACK+"goalPosition")[0]
                self.mc.write(TRACK+"maxVel", value/1000)
            else:
                if kind != self.mode or not 0 <= axis < (6 if kind == "MoveJ" else 3):
                    raise ValueError("Ось недоступна в выбранном режиме")
                expected = self.mc.modes.MANUAL_CART_MODE_M if kind == "MoveL" else self.mc.modes.MANUAL_JOINT_MODE_M
                if self.mc.read("root/Logic/mode")[0] != expected.value:
                    raise ValueError("Дождитесь подтверждения режима")
                if value > (20 if kind == "MoveJ" else 100):
                    raise ValueError("Превышена скорость перемещения")
            self.movement += 1
            self.gesture = self.movement
            speed = radians(value) if kind == "MoveJ" else value/1000
            self.jog = (kind,axis,speed*direction,monotonic()+.32)
            self.tick()
            return self.gesture
        elif name in ("hold","stop"):
            if self.jog and p.get("gesture") == self.gesture:
                if name == "hold" and monotonic()<self.jog[-1]:
                    self.jog = (*self.jog[:3], monotonic()+.32)
                else:
                    self.stop_jog()
        elif name == "grip":
            self.grip(p["on"] is True)
        elif name == "belt":
            self.require(*ACTIVE)
            on = p["on"] is True
            self.mc.write(BELT, on)
            self.log.event("Конвейер · выход DO1 " + ("включён" if on else "выключен"))
        else:
            raise ValueError("Неизвестная команда")

    def view(self):
        return {"phase":self.phase, "title":NAMES[self.phase], "color":COLORS[self.phase],
                "gripBusy":bool(self.grip_request), "connected":self.mc is not None, "mode":self.mode,
                "moving":self.jog[0] if self.jog else None, "fault":self.fault,
                "data":self.data, "events":self.log.events[-120:],
                "stats":self.log.records, "paths":{k:v.name for k,v in self.log.paths.items()},
                "errors":self.log.errors, "pauseAfter":self.pending_pause}
