"""Bindings for the Motorcortex parameter tree in the MotionCore training VM."""
import math
import sys
from pathlib import Path

# The portal installs robot_control next to the project directory.
sys.path.append(str(Path(__file__).resolve().parent.parent))

ARM = "root/ManipulatorControl/"
LOGIC = "root/Logic/"
TRACK = "root/UserParameters/LinearTrack/"
LAMP = "root/AlarmDevices/Light/"
GRIP_COMMAND = "root/UserParameters/IO/Outputs/DO0"
BELT = "root/UserParameters/IO/Outputs/DO1"
GRIP = "root/Simulator/scene/gripper/state"
GRIP_RADIUS = "root/Simulator/scene/gripper/radius"
# This training scene measures reach from the flange. The tool extends 90 mm,
# and the centres of the three parts are 60 mm below their top surfaces.
TRAINING_GRIP_RADIUS = 0.155
OBJECTS = ("target_box_red", "target_box_green", "target_sphere")
HOME = (0, 0, math.pi/2, 0, math.pi/2, 0)
RGB = {"off": [0., 0., 0.], "blue": [0., 0., 1.], "green": [0., 1., 0.],
       "yellow": [1., 1., 0.], "red": [1., 0., 0.]}


class MotionCore:
    def __init__(self):
        import motorcortex as mc
        from robot_control.system_defs import States, StateEvents, Modes, ModeCommands, InterpreterEvents
        self.states, self.events = States, StateEvents
        self.modes, self.commands = Modes, ModeCommands
        self.interpreter = InterpreterEvents
        tree = mc.ParameterTree()
        self.req, self.sub = mc.connect("wss://localhost:5568:5567", mc.MessageTypes(), tree,
                                        certificate="/opt/tools/share/ssl/mcx.cert.crt",
                                        timeout_ms=1200, login="", password="")
        self.paths = {p.path for p in tree.getParameterTree()}
        self.objects = [n for n in OBJECTS if self.body(n) in self.paths]
        self.rgb = None

    @staticmethod
    def body(name):
        return f"root/Simulator/freeBodies/{name}/pose"

    def reply(self, request, path):
        result = request.get()
        if result is None or result.status != 0:
            raise RuntimeError(f"Контроллер отклонил {path}: {result}")
        return result

    def read(self, path):
        return list(self.reply(self.req.getParameter(path), path).value)

    def write(self, path, value):
        self.reply(self.req.setParameter(path, value), path)

    def state_command(self, event):
        self.write(LOGIC + "stateCommand", event.value)

    def set_grip(self, close):
        if close and set(self.objects) == set(OBJECTS) and GRIP_RADIUS in self.paths:
            if self.read(GRIP_RADIUS)[0] < TRAINING_GRIP_RADIUS:
                self.write(GRIP_RADIUS, TRAINING_GRIP_RADIUS)
                if self.read(GRIP_RADIUS)[0] + 1e-6 < TRAINING_GRIP_RADIUS:
                    raise RuntimeError("Симулятор не подтвердил радиус захвата для деталей модуля А.")
        self.write(GRIP_COMMAND, close)

    def mode(self, mode):
        self.write(LOGIC + "modeCommand", mode.value)

    def speed(self, mode, axis, value):
        speeds = [0.] * 6
        speeds[axis] = value
        path = "hostInJointVelocity" if mode == "MoveJ" else "hostInToolVelocity"
        self.write(ARM + path, speeds)

    def zero(self):
        self.write(ARM + "hostInToolVelocity", [0.] * 6)
        self.write(ARM + "hostInJointVelocity", [0.] * 6)
        self.write(ARM + "activateSemiAuto", False)

    def light(self, color):
        if self.rgb != color:
            self.write(LAMP + "defaultOutput", RGB[color])
            self.rgb = color

    def snapshot(self):
        return {
            "state": self.read(LOGIC + "state")[0], "mode": self.read(LOGIC + "mode")[0],
            "joints": self.read(ARM + "jointPositionsActual"), "tcp": self.read(ARM + "manipulatorToolPoseActual"),
            "ticks": self.read("root/Simulator/positionValue"), "grip": bool(self.read(GRIP)[0]),
            "belt": bool(self.read(BELT)[0]), "rail": self.read(TRACK + "goalPosition")[0],
            "rgb": self.read(LAMP + "output"), "objects": {n: self.read(self.body(n))[:3] for n in self.objects},
        }

    def close(self):
        try:
            self.sub.close()
        finally:
            self.req.close()
