import unittest

try:
    import rclpy  # noqa: F401
    import calibrate_belt as cb
    HAVE_ROS = True
except ImportError:
    HAVE_ROS = False

CFG = {"mains_hz": 60, "scripts": {
    "camera-color.py": {"defaults": {}, "cam1": {"OBJ_ROI": [105, 110, 118, 126]}, "cam2": {"OBJ_ROI": [125, 72, 190, 100]}},
    "camera-obj.py": {"defaults": {}},
}}


@unittest.skipUnless(HAVE_ROS, "rclpy를 불러올 수 없다")
class RoiTest(unittest.TestCase):
    """2026-12-15 line2 세울 자리가 cam2 찾는 영역(125, 72, 190, 100)이 아니라 옛 블럭 스크립트 camera-ros.py의
    SEARCH_ROI 가운데(189, 134)로 들어가 있었다. 셀이 그 카메라에서 돌리는 찾기 스크립트의 영역을 쓴다."""

    def test_camera_value_first(self):
        self.assertEqual(cb.camera_roi("cam2", "color", CFG), (125, 72, 190, 100))
        self.assertEqual(cb.roi_center((125, 72, 190, 100)), (220.0, 122.0))

    def test_script_default_when_camera_has_none(self):
        self.assertEqual(cb.camera_roi("cam2", "obj", CFG), (95, 152, 182, 83))     # camera-obj.py의 OBJ_ROI
        self.assertEqual(cb.camera_roi("cam2", "block", CFG), (118, 66, 142, 136))  # camera-ros.py의 SEARCH_ROI


@unittest.skipUnless(HAVE_ROS, "rclpy를 불러올 수 없다")
class AwayTest(unittest.TestCase):
    """잴 때는 공급 반대쪽으로 옮긴다. 예전에는 늘 D+(옛 배치의 카메라 반대쪽)로 옮겨, 공급이 D+인 지금 두 라인에서는
    부품을 세울 자리 너머로 밀었다."""

    def test_against_feed(self):
        self.assertEqual(cb.away_mm(30, 1), -30.0)
        self.assertEqual(cb.away_mm(-30, 1), -30.0)
        self.assertEqual(cb.away_mm(30, -1), 30.0)


if __name__ == "__main__":
    unittest.main()
