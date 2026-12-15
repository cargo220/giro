import unittest

import arm_teleop as at

NEW = {"pose": {"x": 1.0, "y": 2.0, "z": 3.0, "a": 0, "b": 0, "c": 0}, "joints": [0] * 6, "d": 10.0, "time": "t2"}


class ResaveTest(unittest.TestCase):
    """2026-12-15 팔 칸에서 poly_drop을 다시 저장하자 line2 표시(belt)가 지워져, 벨트 2로 보낸 패널이 순서 기록에
    남지 않게 됐다. 다시 저장해도 벨트 표시는 남긴다. 카메라 기준은 예전 자세와 짝이라 지우고 알린다."""

    def test_keeps_belt(self):
        old = {"pose": {}, "belt": "line2", "time": "t1"}
        entry, notes = at.resave_entry(old, NEW)
        self.assertEqual(entry["belt"], "line2")
        self.assertEqual(entry["pose"], NEW["pose"])
        self.assertTrue(any("line2" in n for n in notes))

    def test_drops_camera_ref_with_note(self):
        old = {"pose": {}, "camera_ref": {"line": "line1", "u": 160, "v": 175}}
        entry, notes = at.resave_entry(old, NEW)
        self.assertNotIn("camera_ref", entry)
        self.assertTrue(any("ref" in n for n in notes))

    def test_new_place(self):
        entry, notes = at.resave_entry(None, NEW)
        self.assertEqual(entry, NEW)
        self.assertEqual(notes, [])


class JogLimitTest(unittest.TestCase):
    """arm1도 위 조명 높이라 arm2처럼 낮춰 움직인다. 손 조그도 상한(travel_max_mm)을 넘지 않는다."""

    CFG = {"arms": {"arm1": {"z_min_mm": 40.0, "travel_max_mm": 100.0}, "arm2": {}}}

    def test_up_stops_under_light(self):
        self.assertIsNone(at.jog_z_refusal(self.CFG, "arm1", 90.0, 10.0))
        self.assertIn("travel_max_mm", at.jog_z_refusal(self.CFG, "arm1", 95.0, 10.0))

    def test_down_from_above_is_allowed(self):
        self.assertIsNone(at.jog_z_refusal(self.CFG, "arm1", 190.0, -10.0))   # 원점처럼 높은 데서는 내려올 수 있다

    def test_floor_still_holds(self):
        self.assertIn("z_min_mm", at.jog_z_refusal(self.CFG, "arm1", 45.0, -10.0))

    def test_no_limit_without_setting(self):
        self.assertIsNone(at.jog_z_refusal(self.CFG, "arm2", 150.0, 20.0))


if __name__ == "__main__":
    unittest.main()
