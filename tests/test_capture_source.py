import unittest
from pathlib import Path

import camera_params as cp
import capture_dataset

ROOT = Path(__file__).resolve().parent.parent


class CaptureSourceTest(unittest.TestCase):
    """판정 프레임 수집도 찾기와 같은 노출(8333 µs)·게인(0 dB)을 config/camera.json에서 받는다."""

    def test_exposure_note(self):
        self.assertIsNone(cp.exposure_note(8333))
        self.assertIsNone(cp.exposure_note(16667))
        self.assertIn("정수배가 아니다", cp.exposure_note(7500))
        self.assertIn("정수배가 아니다", cp.exposure_note(4000))
        self.assertIsNone(cp.exposure_note(10000, mains_hz=50))

    def test_board_source_uses_camera_values(self):
        text, rgb = capture_dataset.board_source([8333, 16667], "cam1")
        compile(text, "board", "exec")
        self.assertRegex(text, r"(?m)^EXPOSURES_US = \(8333, 16667,\)$")
        self.assertRegex(text, r"(?m)^GAIN_DB = 0\.0$")
        # 새 cam1(2026-12-14)은 채널 게인을 고정하지 않고 켤 때의 자동 화이트밸런스로 잠근다
        self.assertRegex(text, r"(?m)^RGB_GAIN_DB = None$")
        self.assertIsNone(rgb)
        text, rgb = capture_dataset.board_source([8333], "cam2")          # 예전 보드는 고정값 그대로
        self.assertEqual(rgb, [64.4, 60.0, 63.7])

    def test_gain_after_exposure(self):
        text = (ROOT / "camera-capture.py").read_text(encoding="utf-8")
        first_exp = text.index("sensor.set_auto_exposure(False, exposure_us=EXPOSURES_US[index])")
        self.assertLess(text.index("sensor.set_auto_gain(False, gain_db=GAIN_DB)"), first_exp)
        self.assertGreater(text.index("sensor.set_auto_gain(False, gain_db=GAIN_DB)", first_exp), first_exp)
        loop = text[text.index("while True:"):]
        switch = loop.index("sensor.set_auto_exposure(")
        self.assertIn("sensor.set_auto_gain(False, gain_db=GAIN_DB)", loop[switch:])   # 바꿀 때마다 다시

    def test_usage_examples_use_flicker_multiples(self):
        # 사용 예시를 그대로 따라 해도 8333 µs의 정수배로 모이게 한다(예시가 3000 7500이면 수집이 통째로 버려진다)
        import re
        for name in ("capture.sh", "dataset.md", "capture_dataset.py"):
            text = (ROOT / name).read_text(encoding="utf-8")
            for m in re.finditer(r"--exposure((?: \d+)+)", text):
                for us in m.group(1).split():
                    self.assertIsNone(cp.exposure_note(int(us)), "%s의 예시 --exposure%s" % (name, m.group(1)))

    def test_default_exposure(self):
        text = (ROOT / "capture_dataset.py").read_text(encoding="utf-8")
        self.assertTrue("default=[8333]" in text, "--exposure 기본값이 8333이 아니다")


if __name__ == "__main__":
    unittest.main()
