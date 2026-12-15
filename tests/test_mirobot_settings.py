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


if __name__ == "__main__":
    unittest.main()
