import contextlib
import io
import math
import sys
import types
import unittest
from pathlib import Path

import camera_params as cp

ROOT = Path(__file__).resolve().parent.parent
COLOR = ROOT / "camera-color.py"
OBJ = ROOT / "camera-obj.py"

# 2026-12-10 cam1에서 잰 벨트 색: a 1%~99% = -5.7~3.6, b -16.2~0.4, L 벨트 가운데 17~49
BELT_A, BELT_B = -1.0, -7.0


def block(path, start, end):
    text = path.read_text(encoding="utf-8")
    return text[text.index(start):text.index(end)]


def load_gates():
    """camera-color.py의 색 상자 구간만 떼어 PC에서 돌린다(보드에서 도는 코드와 같은 글)."""
    ns = {"math": math}
    exec(compile(block(COLOR, "# --- 색 상자 시작", "# --- 색 상자 끝"), "camera-color.py(색 상자)", "exec"), ns)
    return ns


def inside(gate, l, a, b):
    l0, l1, a0, a1, b0, b1 = gate
    return l0 <= l <= l1 and a0 <= a <= a1 and b0 <= b <= b1


class GatesTest(unittest.TestCase):
    def setUp(self):
        self.g = load_gates()
        self.boxes = self.g["gates"](BELT_A, BELT_B, 18, 18)

    def test_belt_and_shadow_fall_in_no_box(self):
        for l in (18, 33, 49, 70):
            for a in (-5.7, 3.6, BELT_A):
                for b in (-16.2, 0.4, BELT_B):
                    hits = [c for c, box in zip(self.g["COLORS"], self.boxes) if inside(box, l, a, b)]
                    self.assertEqual(hits, [], "벨트 (L%d a%.1f b%.1f)가 %s 상자에 든다" % (l, a, b, hits))
        # 어두운 그늘·케이블은 색이 흔들려도 L_MIN 아래라 보지 않는다
        self.assertFalse(any(inside(box, 15, 30, 40) for box in self.boxes))

    def test_part_colors_fall_in_their_box(self):
        # 2026-12-10 cam1 실측(8333 µs, 0 dB, 벨트 위 실제 부품, 덩어리 안 색 픽셀의 a·b 평균과 L 가운데값)
        parts = {"RED": (55, 37, 5), "BLUE": (60, -10, -36), "GREEN": (47, -27, -3), "YELLOW": (95, -15, 65),
                 "YELLOW_TABLE": (93, -8, 40)}
        for name, (l, a, b) in parts.items():
            color = name.split("_")[0]
            box = self.boxes[self.g["COLORS"].index(color)]
            self.assertTrue(inside(box, l, a, b), "%s (L%d a%d b%d)가 제 상자 밖이다" % (name, l, a, b))

    def test_boxes_follow_belt_cast(self):
        moved = self.g["gates"](BELT_A + 5, BELT_B + 4, 18, 18)
        for old, new in zip(self.boxes, moved):
            for i, (o, n) in enumerate(zip(old, new)):
                if i < 2 or abs(o) == 128 or o == 127:
                    self.assertEqual(o, n)              # L과 끝까지 열린 쪽은 그대로
                else:
                    self.assertEqual(n - o, 5 if i in (2, 3) else 4)
        self.assertEqual(self.g["gates"](0, 200, 18, 18)[3][4], 127)   # -128~127 밖으로 나가지 않는다

    def test_name_of(self):
        name_of = self.g["name_of"]
        self.assertEqual(name_of(0b1000, 0, 0, 0, 0), "YELLOW")          # 상자 하나면 그 색
        self.assertEqual(name_of(0b0001, 99, 99, 0, 0), "BLUE")
        self.assertEqual(name_of(0b1100, 40, 50, 0, 0), "RED")           # 주황 쪽(51°)은 빨강
        self.assertEqual(name_of(0b1100, 15, 60, 0, 0), "YELLOW")        # 76°는 노랑
        self.assertEqual(name_of(0b0011, -30, -20, 0, 0), "BLUE")        # 청록(-146°)은 파랑이 가깝다(50° vs 72°)
        self.assertEqual(name_of(0b1100, 20, 10, 0, 0), "RED")           # 27°는 빨강
        self.assertEqual(name_of(0b1100, 20, 10, 0, -40), "YELLOW")      # 각도는 벨트 색에서 잰다(68°)
        self.assertEqual(name_of(0, -30, 30, 0, 0), "GREEN")             # 비트가 없으면 네 색 가운데

    def test_follow_cast(self):
        follow = self.g["follow_cast"]
        self.assertEqual(follow(0.0, 0.0, 10.0, -10.0, 0.3, 25), (3.0, -3.0))
        self.assertEqual(follow(2.0, -7.0, 40.0, -7.0, 0.3, 25), (2.0, -7.0))   # 큰 부품을 잰 값은 버린다
        self.assertEqual(follow(0.0, 0.0, -5.0, -8.0, 1.0, 25), (-5.0, -8.0))


class RecoverTest(unittest.TestCase):
    """센서가 가끔 화면을 3초 넘게 못 보낸다(RuntimeError: Frame capture has timed out, 2026-12-10 cam1 셀).
    두 찾기 스크립트는 그 장을 넘기고 센서를 다시 켜(같은 잠금 순서) 결과 줄을 이어 낸다."""

    def check(self, path, part_frame):
        text = path.read_text(encoding="utf-8")
        lines, _, calls = run_board(text, [Frame(), part_frame, TIMEOUT, part_frame, part_frame])
        self.assertIn("센서 다시 켬: Frame capture has timed out.", lines, path.name)
        self.assertEqual([c[0] for c in calls].count("reset"), 2, path.name)
        after = [c[0] for c in calls][[c[0] for c in calls].index("reset", 1):]
        self.assertEqual(after[1:4], ["gain", "exposure", "gain"], path.name)     # 다시 켤 때도 같은 순서
        blocks = [ln for ln in lines if ln.startswith("BLOCKS")]
        # 멈춘 장만 빠진다. camera-color.py는 첫 장을 켤 때 벨트 색 재기에 쓰니 하나 적다.
        self.assertEqual(len(blocks), 3 if path == COLOR else 4, path.name)
        return lines

    def test_color_script_recovers(self):
        self.check(COLOR, Frame([Blob(0b1000)], blob_stats=Stats(80, 88, -5, 60)))

    def test_obj_script_recovers(self):
        self.check(OBJ, Frame([Blob(0)], blob_stats=Stats(80, 88, -5, 60)))


class GainOrderTest(unittest.TestCase):
    """처음 게인을 고정하면 노출이 자동 값으로, 노출을 고정하면 게인이 0 dB로 돌아간다(2026-12-10 cam1).
    그래서 게인 → 노출 → 게인 순서로 잠그고, 값은 실제로 쓰는 0 dB다."""

    def test_gain_after_exposure(self):
        for path in (COLOR, OBJ):
            text = path.read_text(encoding="utf-8")
            exp = text.index("sensor.set_auto_exposure(False, exposure_us=EXPOSURE_US)")
            first = text.index("sensor.set_auto_gain(False, gain_db=GAIN_DB)")
            second = text.index("sensor.set_auto_gain(False, gain_db=GAIN_DB)", exp)
            self.assertLess(first, exp, path.name)       # 노출 앞에도(노출이 자동 값으로 돌아가지 않게)
            self.assertGreater(second, exp, path.name)   # 노출 뒤에도(게인이 0으로 돌아가지 않게)
            self.assertRegex(text, r"(?m)^GAIN_DB = 0\.0")
            self.assertRegex(text, r"(?m)^GAIN_MIN_DB = 0\.0")
            self.assertRegex(text, r"(?m)^GAIN_MAX_DB = 18\.0")


class SameCodeTest(unittest.TestCase):
    def test_brightness_is_same_as_camera_obj(self):
        mine = block(COLOR, "class Brightness", "# --- 밝기 조절 끝")
        theirs = block(OBJ, "class Brightness", "# --- 밝기 조절 끝")
        self.assertEqual(mine, theirs, "camera-obj.py와 camera-color.py의 Brightness가 다르다. 둘을 같이 고친다")

    def test_shipped_config_applies(self):
        for cam in ("cam1", "cam2", None):
            vals, _ = cp.values(cam, COLOR.name)
            compile(cp.apply(COLOR.read_text(encoding="utf-8"), vals), "board", "exec")
        text, notes = cp.prepare(COLOR, "cam1", {"mains_hz": 60, "scripts": {COLOR.name: {
            "defaults": {"EXPOSURE_PERIODS": 2, "AUTO_GAIN": True}}}})
        compile(text, "board", "exec")
        self.assertRegex(text, r"(?m)^EXPOSURE_US = 16667$")
        self.assertRegex(text, r"(?m)^AUTO_GAIN = True$")


# --- 보드 없이 스크립트를 몇 장 돌려 보는 가짜 sensor ---
class Stats:
    def __init__(self, l_med=40, l_uq=48, a=-1, b=-7):
        self.v = dict(l_median=l_med, l_uq=l_uq, a_median=a, b_median=b, a_mean=a, b_mean=b)

    def __getattr__(self, name):
        if name in self.__dict__.get("v", {}):
            return lambda: self.v[name]
        raise AttributeError(name)


class Blob:
    def __init__(self, code, x=150, y=170, w=60, h=30):
        self._code, self._r = code, (x, y, w, h)

    def rect(self):
        return self._r

    def x(self):
        return self._r[0]

    def y(self):
        return self._r[1]

    def w(self):
        return self._r[2]

    def h(self):
        return self._r[3]

    def cx(self):
        return self._r[0] + self._r[2] // 2

    def cy(self):
        return self._r[1] + self._r[3] // 2

    def pixels(self):
        return self._r[2] * self._r[3] * 3 // 4

    def code(self):
        return self._code

    def rotation_deg(self):
        return 3

    def elongation(self):
        return 0.5

    def density(self):
        return 0.75

    def major_axis_line(self):
        return (0, 0, 60, 0)

    def minor_axis_line(self):
        return (0, 0, 0, 30)

    def __getattr__(self, name):            # 펌웨어에 없는 값(solidity 등)은 shape()가 빼고 간다
        raise AttributeError(name)


DRAWN = []        # 가짜 화면에 그린 것(그리기 함수 이름). run_board가 돌 때마다 비운다.


class Frame:
    def __init__(self, blobs=(), roi_stats=None, blob_stats=None, top=60):
        self.blobs, self.roi_stats, self.blob_stats, self.top = list(blobs), roi_stats or Stats(), blob_stats, top

    def get_statistics(self, roi=None, thresholds=None):
        return self.blob_stats if thresholds is not None else self.roi_stats

    def get_histogram(self, roi=None):
        top = self.top
        return types.SimpleNamespace(get_percentile=lambda p: types.SimpleNamespace(l_value=lambda: top))

    def find_blobs(self, thresholds, **kw):
        self.thresholds = thresholds
        return list(self.blobs)

    def compress(self, quality=90):
        return self

    def bytearray(self):
        return b"jpeg"

    def __getattr__(self, name):
        if name.startswith("draw_"):
            return lambda *a, **k: DRAWN.append(name)
        raise AttributeError(name)


class Done(Exception):
    pass


TIMEOUT = object()   # run_board에 넣으면 그 장에서 snapshot이 실물처럼 RuntimeError를 낸다


def run_board(text, frames):
    """frames(첫 장은 켤 때 벨트 색 재기)를 차례로 내주는 가짜 sensor로 글을 돌린다.
    (찍힌 줄, 첫 장을 찍은 뒤에 바꾼 게인 기록, 노출·게인을 부른 차례)를 돌려준다.
    get_gain_db는 마지막으로 넣은 게인을 돌려준다(실제 센서는 노출 뒤에 넣은 게인을 읽힌다)."""
    queue, gains, calls, started = list(frames), [], [], []
    del DRAWN[:]

    def snapshot():
        started.append(1)
        if not queue:
            raise Done()
        item = queue.pop(0)
        if item is TIMEOUT:
            raise RuntimeError("Frame capture has timed out.")
        return item

    fake = types.ModuleType("sensor")
    fake.RGB565, fake.QVGA = 1, 2
    for name in ("set_pixformat", "set_framesize", "skip_frames", "set_auto_whitebal"):
        setattr(fake, name, lambda *a, **k: None)
    fake.reset = lambda: calls.append(("reset", None))

    def set_auto_gain(on, gain_db=None):
        gains.append((gain_db, bool(started)))
        calls.append(("gain", gain_db))

    fake.set_auto_gain = set_auto_gain
    fake.set_auto_exposure = lambda on, exposure_us=None: calls.append(("exposure", exposure_us))
    fake.get_gain_db = lambda: gains[-1][0] if gains else 0.0
    fake.get_exposure_us = lambda: 8333
    fake.snapshot = snapshot
    ubin = types.ModuleType("ubinascii")
    ubin.b2a_base64 = lambda data: b"anBlZw==\n"
    saved = {k: sys.modules.get(k) for k in ("sensor", "ubinascii")}
    sys.modules.update(sensor=fake, ubinascii=ubin)
    out = io.StringIO()
    try:
        with contextlib.redirect_stdout(out):
            try:
                exec(compile(text, "board", "exec"), {"__name__": "__main__"})
            except Done:
                pass
    finally:
        for k, v in saved.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v
    return out.getvalue().splitlines(), [g for g, run in gains if run], calls   # 켤 때 넣은 게인은 뺀다


class BoardRunTest(unittest.TestCase):
    def script(self, **vals):
        return cp.apply(COLOR.read_text(encoding="utf-8"), vals) if vals else COLOR.read_text(encoding="utf-8")

    def test_names_blobs_by_color(self):
        yellow = Frame([Blob(0b1000)], blob_stats=Stats(80, 88, -5, 60))
        orange = Frame([Blob(0b1100)], blob_stats=Stats(60, 70, 40, 50))
        lines, _, _ = run_board(self.script(), [Frame(), yellow, orange, Frame()])
        blocks = [ln for ln in lines if ln.startswith("BLOCKS")]
        self.assertEqual(len(blocks), 3)
        self.assertTrue(blocks[0].startswith("BLOCKS YELLOW@180,185;px=1350;w=60;h=30;rot=3;el=0.50"), blocks[0])
        self.assertTrue(blocks[1].startswith("BLOCKS RED@"), blocks[1])
        self.assertEqual(blocks[2], "BLOCKS")
        import part_shapes
        self.assertEqual(part_shapes.parse(blocks[0][len("BLOCKS "):])[0]["name"], "YELLOW")
        self.assertTrue(any(ln.startswith("색 찾기:") and "벨트 색 a -1.0 b -7.0" in ln for ln in lines))

    def test_draw_frame_off_leaves_frame_clean(self):
        # 모델에 넣을 화면에는 테두리·이름을 그리지 않는다(capture_stream.py, 라인 판단). 줄은 그대로 낸다.
        yellow = Frame([Blob(0b1000)], blob_stats=Stats(80, 88, -5, 60))
        lines, _, _ = run_board(self.script(DRAW_FRAME=False), [Frame(), yellow, yellow])
        self.assertEqual(DRAWN, [])
        self.assertTrue(any(ln.startswith("BLOCKS YELLOW@") for ln in lines))
        run_board(self.script(), [Frame(), yellow])
        self.assertIn("draw_rectangle", DRAWN)                      # 기본은 그린다(IDE·사람이 보는 화면)

    def test_belt_cast_rechecked_only_when_empty(self):
        moved = Stats(40, 48, 9, 3)                                 # 조명이 바뀌어 벨트가 조금 붉고 노래짐
        part = Frame([Blob(0b0100)], roi_stats=Stats(50, 60, 30, 20), blob_stats=Stats(50, 60, 45, 25))
        # 부품이 있는 장에서는 다시 재지 않는다(10장째가 부품이면 넘긴다)
        lines, _, _ = run_board(self.script(), [Frame()] + [part] * 10)
        self.assertFalse(any("상자 다시 정함" in ln for ln in lines))
        lines, _, _ = run_board(self.script(), [Frame()] + [Frame(roi_stats=moved)] * 10)
        recast = [ln for ln in lines if "상자 다시 정함" in ln]
        self.assertEqual(recast, ["벨트 색 a 2.0 b -4.0, 상자 다시 정함"])      # -1→9의 30%, -7→3의 30%

    def test_runtime_order_and_start_line(self):
        lines, _, calls = run_board(self.script(), [Frame(), Frame()])
        kinds = [c[0] for c in calls if c[0] != "reset"]
        # 게인 → 노출 → 게인. 처음 게인을 고정할 때 노출이 자동 값(7600 µs)으로 돌아가고,
        # 노출을 고정하면 게인이 0으로 돌아가서다(2026-12-10 cam1).
        self.assertEqual(kinds[:3], ["gain", "exposure", "gain"])
        self.assertTrue(any(ln.startswith("색 찾기:") and "게인 0.0 dB" in ln for ln in lines), lines[:3])

    def test_auto_gain_starts_from_actual_gain(self):
        clipped = Frame([Blob(0b1000)], blob_stats=Stats(90, 97, -8, 30), top=97)
        _, gains, _ = run_board(self.script(AUTO_GAIN=True), [Frame()] + [clipped] * 6)
        self.assertEqual(gains, [])                       # 0 dB 바닥에서는 더 내리지 않는다
        lines, gains, _ = run_board(self.script(AUTO_GAIN=True, GAIN_DB=6.0), [Frame()] + [clipped] * 3)
        self.assertEqual(gains, [5.0])                    # 실제 게인(6)에서 한 칸
        self.assertIn("밝기 게인 5.0 dB (잘림)", lines)
        _, gains, _ = run_board(self.script(), [Frame()] + [clipped] * 6)
        self.assertEqual(gains, [])                       # 끄면 그대로

    def test_camera_snap_color_tail_runs(self):
        import camera_snap
        text = camera_snap.board_script(2, "cam1", "color")
        green = Frame([Blob(0b0010)], blob_stats=Stats(50, 58, -40, 30))
        lines, _, _ = run_board(text, [Frame(), green, green])
        snaps = [ln for ln in lines if ln.startswith("SNAP ")]
        self.assertEqual(snaps[0].split(" ")[:5], ["SNAP", "0", "-1", "-7", "60"])
        self.assertTrue(snaps[1].split(" ")[5].startswith("GREEN@"))
        self.assertIn("SNAPC 1 GREEN -40 30 50 58", lines)
        self.assertEqual(lines[-1], "IMGEND")

    def test_camera_snap_set_overrides(self):
        import camera_snap
        sets = camera_snap.parse_sets(["GAIN_DB=22", "CHROMA_GAP=15", "OBJ_ROI=(90, 150, 190, 85)", "EXPOSURE_PERIODS=2"])
        text = camera_snap.board_script(2, "cam1", "color", sets)
        self.assertRegex(text, r"(?m)^GAIN_DB = 22(\s+#.*)?$")
        self.assertRegex(text, r"(?m)^CHROMA_GAP = 15")
        self.assertRegex(text, r"(?m)^OBJ_ROI = \(90, 150, 190, 85\)")
        self.assertRegex(text, r"(?m)^EXPOSURE_US = 16667")
        for bad in (["GAIN_DB"], ["gain_db=1"], ["GAIN_DB=abc"]):
            with self.assertRaises(ValueError):
                camera_snap.parse_sets(bad)
        with self.assertRaises(ValueError):
            camera_snap.board_script(2, "cam1", "color", {"NO_SUCH": 1})


if __name__ == "__main__":
    unittest.main()
