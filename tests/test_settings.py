import os
import unittest

import serial

import devices
import mirobot as mb
from tests.fake_mirobot import FakeClock, FakeSerial


class SettingsTest(unittest.TestCase):
    def test_arm_value_wins_then_top_then_default(self):
        cfg = {"safe_z_mm": 150.0, "arms": {"arm1": {"safe_z_mm": 120.0}, "arm2": {}}}
        self.assertEqual(mb.arm_setting(cfg, "arm1", "safe_z_mm"), 120.0)
        self.assertEqual(mb.arm_setting(cfg, "arm2", "safe_z_mm"), 150.0)
        self.assertEqual(mb.arm_setting(cfg, "arm2", "approach_mm", 20.0), 20.0)
        self.assertIsNone(mb.arm_setting(cfg, "arm2", "z_min_mm"))

    def test_arm_for_controller(self):
        cfg = {"arms": {"arm1": {"controller": "ctrl1"}, "arm2": {"controller": "ctrl2"}}}
        self.assertEqual(mb.arm_for_controller(cfg, "ctrl2"), "arm2")
        self.assertIsNone(mb.arm_for_controller(cfg, "ctrl9"))

    def test_line_for_controller(self):
        cfg = {"lines": {"line1": {"controller": "ctrl1"}, "line2": {"controller": "ctrl2", "namespace": "line2"}}}
        self.assertEqual(devices.line_for_controller("ctrl2", cfg)[0], "line2")
        self.assertEqual(devices.line_for_controller("ctrl9", cfg), (None, None))

    def test_goto_sends_up_over_down(self):
        clock = FakeClock(); ser = FakeSerial(clock)
        arm = mb.Arm(mb.Controller(ser), "arm1", None)
        ser.pose.update(x=200.0, y=0.0, z=80.0)
        self.assertTrue(arm.goto({"x": 220.0, "y": 30.0, "z": 60.0, "a": 0.0, "b": 0.0, "c": 0.0}, 150.0, 2000))
        moves = [c for c in ser.log if c.startswith("M20 G90")]
        self.assertEqual(len(moves), 3)
        self.assertIn("Z150.00", moves[0]); self.assertIn("X220.00", moves[1]); self.assertIn("Z150.00", moves[1])
        self.assertIn("Z60.00", moves[2])

    def test_goto_sends_nothing_without_status(self):
        clock = FakeClock(); ser = FakeSerial(clock)
        ser.silent = True
        arm = mb.Arm(mb.Controller(ser), "arm1", None)
        self.assertFalse(arm.goto({"x": 1.0, "y": 0.0, "z": 60.0, "a": 0.0, "b": 0.0, "c": 0.0}, 150.0, 2000))
        self.assertEqual([c for c in ser.log if c.startswith("M2")], [])

    def test_fake_serial_status_and_belt(self):
        clock = FakeClock(); ser = FakeSerial(clock)
        ser.write(b"M21 G91 G01 D-10.00 F900\r\n"); ser.write(b"M20 G91 G01 X5.00 Y0.00 Z0.00 A0 B0 C0.00 F2000\r\n")
        ser.write(b"?\r\n")
        status = mb.parse_status(ser.read(4096).decode().splitlines()[-1])
        self.assertEqual(status["state"], "Run"); self.assertAlmostEqual(status["d"], 0.0)   # 아직 첫 줄 실행 중
        clock.advance(0.7); ser.write(b"?\r\n")
        status = mb.parse_status(ser.read(4096).decode().splitlines()[-1])
        self.assertAlmostEqual(status["d"], -10.0); self.assertAlmostEqual(status["pose"]["x"], 198.67)  # 팔은 그 뒤
        clock.advance(0.3); ser.write(b"?\r\n")
        status = mb.parse_status(ser.read(4096).decode().splitlines()[-1])
        self.assertEqual(status["state"], "Idle"); self.assertAlmostEqual(status["pose"]["x"], 203.67)

    def test_fake_serial_pump_hold_home_reject(self):
        clock = FakeClock(); ser = FakeSerial(clock)
        ser.write(b"M20 G90 G01 X210.00 Y0.00 Z200.00 A0 B0 C0 F2000\r\n")
        ser.write(b"M3 S1000\r\n")
        self.assertEqual(ser.pump, 1000)                 # 줄을 기다리지 않고 바로
        ser.reject_next = "Error,A102,Soft limit:X"
        ser.write(b"M20 G90 G01 X999.00 Y0.00 Z200.00 A0 B0 C0 F2000\r\n")
        self.assertIn("Error,A102,Soft limit:X", ser.read(4096).decode())
        clock.advance(0.3)
        self.assertAlmostEqual(ser.pose["x"], 210.0)
        ser.write(b"$H\r\n"); clock.advance(0.5)
        ser.write(b"?\r\n")
        self.assertEqual(mb.parse_status(ser.read(4096).decode().splitlines()[-1])["state"], "Home")
        clock.advance(0.6)
        self.assertEqual(ser.state, "Idle"); self.assertAlmostEqual(ser.pose["x"], 198.67)
        ser.state = "Hold"
        ser.write(b"M21 G91 G01 D5.00 F900\r\n"); clock.advance(5)
        self.assertEqual(ser.d, 0.0)
        ser.write(b"~"); self.assertEqual(ser.state, "Idle")
        self.assertEqual(ser.log[-1], "~")
        self.assertEqual(ser.history[-1][0], "~")

    def test_fake_serial_joint_sding_fail(self):
        clock = FakeClock(); ser = FakeSerial(clock)
        ser.write(b"M21 G91 G01 Z5.00 F600\r\n"); clock.advance(0.3)
        self.assertAlmostEqual(ser.joints["J3"], 5.0)
        ser.sding = True
        ser.write(b"M21 G91 G01 D5.00 F900\r\n")
        self.assertEqual(ser.d, 0.0)
        ser.write(b"?\r\n")
        self.assertIn("SDing", ser.read(4096).decode())
        ser.fail = True
        with self.assertRaises(serial.SerialException):
            ser.write(b"?\r\n")

    def test_second_open_of_same_port_fails(self):
        master, slave = os.openpty()
        path = os.ttyname(slave)
        first = mb.open_serial(path, 115200)
        with self.assertRaises(serial.SerialException):
            mb.open_serial(path, 115200)
        first.close(); os.close(master); os.close(slave)


if __name__ == "__main__":
    unittest.main()
