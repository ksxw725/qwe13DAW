"""Offline regression for the real station tick loop. No Motorcortex connection."""
from copy import deepcopy
from math import dist, pi
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

from motioncore import ARM, HOME, OBJECTS, PYRAMID_TOP
from station import SortingCell


class TestAutomatic(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.cell = SortingCell(tmp.name)
        self.now = 10.0
        for module in ("station", "controller"):
            timer = patch(module + ".monotonic", side_effect=lambda: self.now)
            timer.start()
            self.addCleanup(timer.stop)

        # The synthetic robot uses its first three joint coordinates as TCP xyz.
        # This lets joint and Cartesian commands update the same observed position.
        self.mc = self.cell.mc = Mock()
        self.cell.phase = "ready"
        self.tcp = [.4, -.1, .30, pi/2, 0, -pi]
        self.joints = self.tcp.copy()
        self.objects = dict(zip(OBJECTS, ([.43,-.1,.06], [.38,.1,.06], [.5,.2,.06])))
        self.velocity = [0.] * 6
        self.mode = self.mc.commands.GOTO_PAUSE_E
        self.mc.mode.side_effect = self.set_mode
        self.mc.modes.MANUAL_CART_MODE_M.value = self.mc.commands.GOTO_MANUAL_CART_MODE_E
        self.mc.modes.SEMI_AUTO_M.value = self.mc.commands.GOTO_SEMI_AUTO_E
        self.mc.zero.side_effect = self.stop
        self.mc.write.side_effect = self.write
        self.mc.snapshot.side_effect = self.snapshot
        self.mc.set_grip.side_effect = self.set_grip
        self.grip = self.miss = False
        self.held = None
        self.cell.data = self.snapshot()
        for key, xyz in {"via":[.05,.35,.30], "A1":[-.3,.2,.12], "B1":[-.3,.3,.12]}.items():
            pose = xyz + [pi/2, 0, -pi]
            self.cell.sort.teach(key, pose, pose)

    def set_mode(self, mode):
        self.mode = mode

    def stop(self):
        self.velocity = [0.] * 6

    def write(self, key, value):
        if key == ARM + "hostInToolVelocity":
            self.velocity = value
        elif key == ARM + "semiAutoMotionGenerator/target":
            self.goal = value
        elif key == ARM + "activateSemiAuto" and value:
            self.joints = self.goal.copy()
            self.tcp = [.4,-.1,.30,pi/2,0,-pi] if tuple(self.goal) == HOME else self.goal.copy()

    def set_grip(self, close):
        self.grip = close
        self.held = None
        if close and not self.miss:
            nearest = min(self.objects, key=lambda n: dist(self.objects[n], self.tcp[:3]))
            if dist(self.objects[nearest], self.tcp[:3]) < .07:
                self.held = nearest

    def snapshot(self):
        return dict(state=self.mc.states.ENGAGED_S.value, mode=self.mode,
                    tcp=self.tcp.copy(), joints=self.joints.copy(), grip=self.grip,
                    objects=deepcopy(self.objects))

    def step(self):
        dt = .125
        self.now += dt
        if any(self.velocity):
            self.tcp = [v + dt*speed for v, speed in zip(self.tcp, self.velocity)]
            self.joints = self.tcp.copy()
        if self.held:
            x,y,z = self.tcp[:3]
            self.objects[self.held] = [x,y,z-.06]
        self.cell.tick()

    def until(self, phase):
        for _ in range(1600):
            if self.cell.phase == phase:
                return
            self.step()
        self.fail(f"Expected {phase}, got {self.cell.phase}: {self.cell.operation}")

    def start(self, codes):
        for code in codes:
            self.cell.command("queue_add", {"category":code})
        self.cell.command("auto_start", {})

    def test_manual_calibration_does_not_block_automatic_sorting(self):
        red = self.objects[OBJECTS[0]]
        self.tcp[:3] = [red[0], red[1], red[2] + .06]
        self.cell.command("manual", {})
        self.cell.command("grip", {"on": True})
        self.step()
        self.tcp[0] += .05
        self.step()
        self.cell.command("queue_add", {"category": "A"})
        with self.assertRaises(ValueError):
            self.cell.command("auto_start", {})
        self.cell.command("grip", {"on": False})
        with self.assertRaises(ValueError):
            self.cell.command("auto_start", {})
        self.step()
        self.cell.command("auto_teach", {"point": "pick_A"})
        messages = [message for _, message in self.cell.log.events]
        self.assertTrue(any("Схват закрыт" in msg for msg in messages))
        self.assertTrue(any("Схват открыт" in msg for msg in messages))
        self.assertFalse(self.cell.log.records)
        self.cell.command("auto_start", {})
        self.until("ready")
        self.assertEqual([row[5] for row in self.cell.log.records], ["A1"])

    def test_home_retries_after_controller_falls_back_to_manual(self):
        self.cell.command("home", {})
        self.mode = self.mc.modes.MANUAL_JOINT_MODE_M.value
        self.mc.mode.reset_mock()
        self.step()
        self.mc.mode.assert_not_called()
        self.step()
        self.mc.mode.assert_called_once_with(self.mc.commands.GOTO_SEMI_AUTO_E)
        self.until("ready")
        self.assertEqual(self.joints, list(HOME))

    def test_off_return_does_not_override_estop(self):
        self.cell.command("off", {})
        self.mode = self.mc.modes.PAUSE_M.value
        self.step()
        self.cell.command("estop", {})
        self.mc.mode.reset_mock()
        self.step()
        self.step()
        self.assertEqual(self.cell.phase, "estop")
        self.mc.mode.assert_not_called()

    def test_two_transfers_pause_and_resume(self):
        self.start("AB")
        for _ in range(10):
            self.step()
        self.cell.command("pause", {})
        paused_position = self.tcp.copy()
        for _ in range(10):
            self.step()
        self.assertEqual(self.tcp, paused_position)
        self.assertEqual(self.cell.phase, "auto_paused")
        self.cell.command("auto_start", {})
        self.until("ready")
        self.assertEqual([row[5] for row in self.cell.log.records], ["A1","B1"])
        for name, xyz in zip(OBJECTS, ([-.3,.2,.06], [-.3,.3,.06])):
            self.assertLess(dist(self.objects[name], xyz), .01)
        self.assertEqual(self.cell.sort.counts, {"A":1,"B":1,"C":0})

    def test_reject_is_counted_once_even_if_return_is_interrupted(self):
        target = self.cell.sort.points["A1"]
        self.cell.sort.teach("R", target["tcp"], target["joints"])
        self.start("R")
        for _ in range(1600):
            self.step()
            if self.cell.log.records:
                break
        self.assertEqual(self.cell.sort.counts, {"A":0, "B":0, "C":0})
        self.assertEqual(len(self.cell.log.records), 1)
        self.assertEqual(self.cell.log.records[0][4:6], ["Брак", "Сброс брака"])
        self.assertEqual(self.cell.sort.queue, [])
        self.cell.command("estop", {})
        self.assertEqual(len(self.cell.sort.completed), 1)

    def test_missed_grip_preserves_queue(self):
        self.miss = True
        self.start("A")
        self.until("estop")
        self.assertIn("не поднялась", self.cell.fault)
        self.assertEqual(self.cell.sort.queue, ["A"])
        self.assertFalse(self.cell.log.records)

    def test_category_a_can_pick_pyramid_top(self):
        self.objects[PYRAMID_TOP] = [.34, -.26, .06]
        old_red = self.objects[OBJECTS[0]].copy()
        self.cell.command("auto_demo_a", {"body": PYRAMID_TOP})
        self.cell.command("auto_save", {"path": "pyramid"})
        self.cell.command("auto_demo_a", {"body": OBJECTS[0]})
        self.cell.command("auto_load", {"path": "pyramid"})
        self.start("A")
        self.until("ready")
        self.assertLess(dist(self.objects[PYRAMID_TOP], [-.3, .2, .06]), .01)
        self.assertEqual(self.objects[OBJECTS[0]], old_red)
        self.assertEqual(self.cell.log.records[0][3], "Верхний куб пирамиды")

    def test_teaching_pyramid_top_at_home_keeps_the_verified_contact(self):
        # TCP and cube centre from the verified pyramid-A1 pick (metres).
        self.objects[PYRAMID_TOP] = [-.900, -.005, .300]
        home_tcp = self.tcp.copy()
        self.tcp = [-.872, -.005, .351, -.979, 0, -3.135]
        self.joints = [-2.980, .986, .368, .233, 1.568, .430]
        self.cell.command("auto_teach", {"point": "pick_top"})
        expected = {"tcp": self.tcp.copy(), "joints": self.joints.copy(),
                    "object_center": self.objects[PYRAMID_TOP].copy()}
        self.assertEqual(self.cell.sort.points["pick_top"], expected)

        self.tcp, self.joints = home_tcp, list(HOME)
        with self.assertRaises(ValueError):
            self.cell.command("auto_teach", {"point": "pick_top"})
        self.assertEqual(self.cell.sort.points["pick_top"], expected)

    def test_loaded_home_pick_is_rejected_before_motion(self):
        center = [-.900, -.005, .300]
        self.objects[PYRAMID_TOP] = center
        self.cell.sort.set_demo_a(PYRAMID_TOP)
        # Former versions stored Home TCP alongside the correct measured centre.
        self.cell.sort.teach("pick_top", self.tcp, list(HOME), center)
        via = [.05, .35, .55, pi/2, 0, -pi]
        self.cell.sort.teach("via", via, via)
        self.cell.sort.add("A")
        self.cell.sort.save("old-home-pick")
        self.cell.command("auto_load", {"path": "old-home-pick"})
        with self.assertRaises(ValueError):
            self.cell.command("auto_start", {})
        self.assertIsNone(self.cell.transfer)
        self.assertEqual(self.cell.sort.queue, ["A"])
        self.assertFalse(self.cell.log.records)
        self.mc.mode.assert_not_called()
        self.mc.set_grip.assert_not_called()

    def test_status_colours(self):
        for phase, colour in (
            ("off", "blue"), ("ready", "blue"), ("manual", "green"),
            ("auto", "green"), ("pause", "yellow"), ("auto_paused", "yellow"),
            ("auto_full", "yellow"), ("estop", "red"), ("disconnected", "off"),
        ):
            with self.subTest(phase=phase):
                self.cell.phase = phase
                self.assertEqual(self.cell.view()["color"], colour)

    def test_connection_and_disconnect_status(self):
        self.cell.mc = None
        sample = dict(self.snapshot(), state=self.mc.states.OFF_S.value)
        self.mc.snapshot.side_effect = lambda: sample
        with patch("controller.MotionCore", return_value=self.mc):
            self.cell.connect()
        self.assertTrue(self.cell.view()["connected"])
        self.assertEqual(self.cell.phase, "off")
        self.cell.disconnect("Нет связи")
        self.assertFalse(self.cell.view()["connected"])
        self.assertEqual(self.cell.phase, "disconnected")
        self.assertEqual(self.cell.view()["color"], "off")
        self.mc.close.assert_called_once()

    def test_common_feeder_waits_then_transfers(self):
        red = OBJECTS[0]
        original = self.objects[red].copy()
        self.tcp[:3] = [original[0], original[1], original[2] + .06]
        self.joints = self.tcp.copy()
        self.cell.command("auto_mode", {"mode": "common"})
        self.cell.command("auto_teach", {"point": "pick"})
        self.objects[red] = [.50, -.3, .06]
        self.start("A")
        for _ in range(10):
            self.step()
        self.assertEqual(self.cell.phase, "auto_waiting")
        self.assertEqual(self.cell.view()["title"], "Ожидание подачи детали")
        self.assertEqual(self.cell.view()["color"], "blue")
        self.assertEqual(self.cell.sort.queue, ["A"])
        self.assertIsNone(self.cell.transfer)
        self.mc.set_grip.assert_not_called()
        self.cell.command("pause", {})
        self.step()
        self.assertEqual(self.cell.view()["color"], "yellow")
        self.cell.command("auto_start", {})
        self.assertEqual(self.cell.phase, "auto_waiting")
        self.assertEqual(self.cell.view()["color"], "blue")
        self.objects[red] = original
        self.step()
        self.assertEqual(self.cell.phase, "auto")
        self.assertEqual(self.cell.view()["color"], "green")
        self.until("ready")
        self.assertEqual(self.cell.sort.queue, [])
        self.assertEqual([row[5] for row in self.cell.log.records], ["A1"])
        self.assertLess(dist(self.objects[red], [-.3, .2, .06]), .01)

    def test_overflow_replacement_and_estop(self):
        self.cell.sort.counts["A"] = 4
        self.start("A")
        self.assertEqual(self.cell.phase, "auto_full")
        self.mc.set_grip.assert_not_called()
        self.assertEqual(self.cell.view()["auto"]["full"], "A")
        for _ in range(4):
            self.step()
        self.assertEqual(self.cell.phase, "auto_full")
        self.assertIsNone(self.cell.transfer)
        self.assertEqual(self.cell.view()["color"], "yellow")
        self.assertEqual(self.cell.sort.queue, ["A"])
        self.cell.command("auto_empty", {"category":"A"})
        self.step()
        self.assertEqual(self.cell.phase, "auto")
        self.assertEqual(self.cell.slot, "A1")
        self.assertIsNone(self.cell.view()["auto"]["full"])
        self.assertEqual(self.cell.view()["color"], "green")
        self.cell.command("estop", {})
        self.step()
        self.assertEqual(self.cell.phase, "estop")
        self.assertEqual(self.cell.view()["color"], "red")
        self.mc.state_command.assert_called_with(self.mc.events.EMERGENCY_STOP_E)
        self.assertIsNone(self.cell.transfer)
        self.assertEqual(self.cell.sort.queue, ["A"])
        self.assertFalse(self.cell.log.records)


if __name__ == "__main__":
    unittest.main()
