import json
import re
import tempfile
import unittest
from pathlib import Path

import camera_params as cp

ROOT = Path(__file__).resolve().parent.parent
OBJ = ROOT / "camera-obj.py"


def load_brightness():
    """camera-obj.py의 밝기 조절 구간만 떼어 PC에서 돌린다(보드에서 도는 코드와 같은 글)."""
    text = OBJ.read_text(encoding="utf-8")
    part = text[text.index("# --- 밝기 조절 시작"):text.index("# --- 밝기 조절 끝")]
    ns = {}
    exec(compile(part, "camera-obj.py(밝기 조절)", "exec"), ns)
    return ns["Brightness"]


def ctl(**kw):
    args = dict(gain=24.0, lo=12.0, hi=30.0, step=1.0, clip_l=95, dark_room=8, release_l=10, hold=3, settle=4)
    args.update(kw)
    return load_brightness()(**args)


class ValuesTest(unittest.TestCase):
    CFG = {"mains_hz": 60, "scripts": {"camera-obj.py": {
        "defaults": {"EXPOSURE_PERIODS": 1, "GAIN_DB": 24.0, "AUTO_GAIN": False},
        "cam2": {"GAIN_DB": 27.0, "AUTO_GAIN": True}}}}

    def test_exposure_periods_and_camera_override(self):
        vals, notes = cp.values("cam1", "camera-obj.py", self.CFG)
        self.assertEqual(vals, {"GAIN_DB": 24.0, "AUTO_GAIN": False, "EXPOSURE_US": 8333})
        vals, _ = cp.values("cam2", "camera-obj.py", self.CFG)
        self.assertEqual((vals["GAIN_DB"], vals["AUTO_GAIN"]), (27.0, True))
        self.assertEqual(cp.values(None, "camera-ros.py", self.CFG), ({}, []))
        cfg50 = dict(self.CFG, mains_hz=50)
        self.assertEqual(cp.values("cam1", "camera-obj.py", cfg50)[0]["EXPOSURE_US"], 10000)
        two = {"mains_hz": 60, "scripts": {"camera-obj.py": {"defaults": {"EXPOSURE_PERIODS": 2}}}}
        self.assertEqual(cp.values("cam1", "camera-obj.py", two)[0]["EXPOSURE_US"], 16667)

    def test_flicker_warning_and_bad_periods(self):
        cfg = {"mains_hz": 60, "scripts": {"camera-obj.py": {"defaults": {"EXPOSURE_US": 5000}}}}
        _, notes = cp.values("cam1", "camera-obj.py", cfg)
        self.assertIn("정수배가 아니다", notes[0])
        cfg = {"mains_hz": 60, "scripts": {"camera-obj.py": {"defaults": {"EXPOSURE_US": 16667}}}}
        self.assertEqual(cp.values("cam1", "camera-obj.py", cfg)[1], [])
        cfg = {"mains_hz": 60, "scripts": {"camera-obj.py": {"defaults": {"EXPOSURE_PERIODS": 0}}}}
        with self.assertRaises(ValueError):
            cp.values("cam1", "camera-obj.py", cfg)

    def test_camera_name(self):
        self.assertEqual(cp.camera_name("cam2"), "cam2")
        self.assertIsNone(cp.camera_name("/dev/ttyACM0"))
        self.assertIsNone(cp.camera_name("auto"))


class ApplyTest(unittest.TestCase):
    TEXT = "A = 1\nB = (1, 2)   # 설명\nFLAG = False\nAB = 5\n"

    def test_replace_keeps_comment(self):
        out = cp.apply(self.TEXT, {"B": [3, 4], "FLAG": True, "A": 2.5})
        self.assertIn("A = 2.5\n", out)
        self.assertIn("B = (3, 4)   # 설명\n", out)
        self.assertIn("FLAG = True\n", out)
        self.assertIn("AB = 5\n", out)                  # 이름이 앞부분만 같은 줄은 건드리지 않는다
        self.assertEqual(cp.literal(["x"]), "('x',)")

    def test_missing_name_is_error(self):
        with self.assertRaises(ValueError):
            cp.apply(self.TEXT, {"GAIN_DB": 20.0})
        with self.assertRaises(ValueError):
            cp.apply("A = 1\nA = 2\n", {"A": 3})

    def test_prepare_real_script(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "camera.json"
            path.write_text(json.dumps({"mains_hz": 60, "scripts": {"camera-obj.py": {
                "defaults": {"EXPOSURE_PERIODS": 1, "AUTO_GAIN": True, "GAIN_DB": 22.0}}}}), encoding="utf-8")
            text, notes = cp.prepare(OBJ, "cam1", cp.load(path))
        compile(text, "board", "exec")
        self.assertRegex(text, r"(?m)^AUTO_GAIN = True$")
        self.assertRegex(text, r"(?m)^GAIN_DB = 22\.0$")
        self.assertRegex(text, r"(?m)^EXPOSURE_US = 8333$")
        self.assertIn("AUTO_GAIN=True", notes[0])

    def test_shipped_config_matches_script(self):
        # 저장소의 config/camera.json 값 이름이 모두 camera-obj.py에 있어야 올릴 수 있다
        for cam in ("cam1", "cam2"):
            vals, notes = cp.values(cam, "camera-obj.py")
            cp.apply(OBJ.read_text(encoding="utf-8"), vals)
            self.assertEqual(vals["EXPOSURE_US"] % 8333 <= 1 or vals["EXPOSURE_US"] % 8333 >= 8332, True)


class BrightnessTest(unittest.TestCase):
    """노랑이 잘리면 게인을 내리고, 어두운 부품이 기준에 겨우 걸리면 올리되 잘렸던 게인 위로는 올리지 않는다."""

    def feed(self, c, n, roi_top=60, uq=None, med=None, level=50):
        out = []
        for _ in range(n):
            g = c.update(roi_top, uq, med, level)
            if g is not None:
                out.append(g)
        return out

    def test_yellow_clip_lowers_after_hold(self):
        c = ctl()
        self.assertEqual(self.feed(c, 2, uq=98, med=90), [])        # 두 장으로는 바꾸지 않는다
        self.assertEqual(self.feed(c, 1, uq=98, med=90), [23.0])     # 세 장째 내린다
        self.assertEqual(c.why, "잘림")
        self.assertEqual(self.feed(c, 4, uq=98, med=90), [])         # 바꾼 뒤 네 장은 보지 않는다
        self.assertEqual(self.feed(c, 3, uq=98, med=90), [22.0])
        self.assertEqual(self.feed(c, 14, roi_top=96), [21.0, 20.0])  # 영역 밝은 쪽이 잘려도 내린다(4장 쉬고 3장마다)

    def test_dark_raises_until_clip_limit(self):
        c = ctl()
        self.feed(c, 3, uq=97, med=80)                               # 노랑이 잘려 23으로 내림, 올림 제한 24
        self.assertEqual(c.gain, 23.0)
        # 노랑이 아직 있는데(상위 사분위 90, 놓아줌 기준 85보다 밝음) 어두운 면도 보이면 24까지는 올리지 않는다
        self.assertEqual(self.feed(c, 20, uq=90, med=52, level=50), [])
        # 노랑이 나가면(상위 사분위 80) 제한이 풀려 올린다
        self.assertEqual(self.feed(c, 7, uq=80, med=52, level=50), [24.0])
        self.assertEqual(c.why, "어두움")

    def test_bounds_and_quiet(self):
        c = ctl(gain=12.0)
        self.assertEqual(self.feed(c, 10, uq=99), [])                # 하한에서는 더 내리지 않는다
        c = ctl(gain=30.0)
        self.assertEqual(self.feed(c, 10, uq=60, med=51, level=50), [])   # 상한에서는 더 올리지 않는다
        c = ctl()
        self.assertEqual(self.feed(c, 30, roi_top=70, uq=70, med=70, level=50), [])   # 알맞으면 그대로
        self.assertEqual(self.feed(c, 30), [])                        # 덩어리가 없으면 그대로

    def test_alternating_does_not_flap(self):
        c = ctl()
        out = []
        for k in range(30):
            out += self.feed(c, 1, uq=98 if k % 2 else 60, med=52, level=50)
        self.assertEqual(out, [])                                     # 한 장씩 오가면 바꾸지 않는다


if __name__ == "__main__":
    unittest.main()
