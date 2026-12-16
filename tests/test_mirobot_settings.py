import unittest

import mirobot as mb

DUMP = ["$1=0 (step idle delay, msec)", "$110=11000.000 (J4 max rate, mm/min)", "$52 =0 (Enable serial_2 sensor mode)",
        "Settings for robot:", "$124=180.000 (J1 accel, mm/sec^2)"]


class SettingsTest(unittest.TestCase):
    """2026-12-15 arm1(보드 3)의 속도·가속이 arm2(보드 4)보다 훨씬 세서 낮춘다. 바꾸기 전 값을 읽고, 쓸 것만 고른다."""

    def test_parse(self):
        self.assertEqual(mb.parse_settings(DUMP), {1: 0.0, 110: 11000.0, 52: 0.0, 124: 180.0})

    def test_plan_only_changes(self):
        cur = mb.parse_settings(DUMP)
        plan = mb.settings_plan(cur, {110: 6000, 124: 180, 1: 10})
        self.assertEqual(plan, [(1, 0.0, 10), (110, 11000.0, 6000)])

    def test_plan_rejects_unknown(self):
        with self.assertRaises(ValueError):
            mb.settings_plan(mb.parse_settings(DUMP), {999: 1})

    def test_parse_wanted(self):
        self.assertEqual(mb.parse_wanted(["$110=6000", "$1=10"]), {110: 6000.0, 1: 10.0})
        with self.assertRaises(ValueError):
            mb.parse_wanted(["110=6000"])


GOOD = ("<Idle,Angle(ABCDXYZ):0.000,-25.738,79.998,674.418,-79.988,-30.319,56.047,"
        "Cartesian coordinate(XYZ RxRyRz):23.661,-134.018,105.613,0.000,0.000,0.000,Pump PWM:0,Valve PWM:0,Motion_MODE:0>")


class StatusLineTest(unittest.TestCase):
    def test_broken_number_is_not_a_status(self):
        # 2026-12-15 현장: USB 오류로 깨진 상태 줄(674.4.18)에서 float 변환이 터져 셀이 컨트롤러를 끊긴 것으로 뒀다
        self.assertEqual(mb.parse_status(GOOD)["pose"]["z"], 105.613)
        for bad in (GOOD.replace("674.418", "674.4.18"), GOOD.replace("-30.319", "-"), GOOD.replace("23.661", ".")):
            self.assertIsNone(mb.parse_status(bad))


if __name__ == "__main__":
    unittest.main()
