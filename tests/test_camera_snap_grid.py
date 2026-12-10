import unittest

import numpy as np

import camera_snap


class GridTest(unittest.TestCase):
    """--grid: 카메라 좌표 20 px마다 선을 긋는다(화면은 2배로 키운 뒤라 40 px마다)."""

    def test_lines_on_camera_pixels(self):
        img = np.zeros((480, 640, 3), np.uint8)              # 카메라 320×240을 2배로 키운 화면
        camera_snap.draw_grid(img)
        self.assertTrue(img[200, 80].any())                  # x 40(카메라) → 화면 80에 선
        self.assertTrue(img[80, 300].any())                  # y 40 → 화면 80에 선
        self.assertFalse(img[201, 81].any())                 # 선 사이는 그대로
        self.assertTrue((img[300, 40] == 90).all())          # x 20은 옅은 선(숫자 없음)


if __name__ == "__main__":
    unittest.main()
