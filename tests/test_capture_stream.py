import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

import capture_stream as cs


def frame(value=100, w=8, h=6):
    rgb = np.full((h, w, 3), value, np.uint8)
    return {"width": w, "height": h, "data": rgb.tobytes()}


META = {"part_id": "4tank-blue", "model": "4_tank", "color": "blue", "state": "ok", "camera": "cam1"}


class BoardSourceTest(unittest.TestCase):
    def test_clean_frames_same_settings(self):
        text = cs.board_source("cam1")
        compile(text, "board", "exec")
        self.assertRegex(text, r"(?m)^DRAW_FRAME = False$")
        self.assertRegex(text, r"(?m)^GAIN_DB = 0\.0$")
        self.assertRegex(text, r"(?m)^EXPOSURE_US = 8333$")
        self.assertRegex(text, r"(?m)^AUTO_GAIN = False$")


class ValidateTest(unittest.TestCase):
    def test_bad_inputs(self):
        self.assertIsNone(cs.problem("4tank-blue", "4_tank", "blue"))
        self.assertIn("부품 ID", cs.problem("4tank blue", "4_tank", "blue"))
        self.assertIn("모델", cs.problem("x", "4tank", "blue"))
        self.assertIn("색", cs.problem("x", "4_tank", "purple"))

    def test_part_type_from_model(self):
        self.assertEqual(cs.part_type("M2"), "muffler")
        self.assertEqual(cs.part_type("3_under_L"), "cowl")


class RecorderTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.out = Path(self.tmp.name) / "4tank-blue"

    def tearDown(self):
        self.tmp.cleanup()

    def test_saves_every_interval_with_latest_blocks(self):
        rec = cs.Recorder(self.out, META, every=0.2)
        msgs = rec.feed_text("색 찾기: 노출 8300 us, 게인 -0.0 dB, 영역 (95, 152, 182, 83), 벨트 색 a -2.0 b -6.0\n"
                             "BLOCKS BLUE@205,183;px=3920;w=90;h=67\nBLO")
        self.assertEqual(msgs, ["색 찾기: 노출 8300 us, 게인 -0.0 dB, 영역 (95, 152, 182, 83), 벨트 색 a -2.0 b -6.0"])
        self.assertEqual(rec.settings, {"exposure_us": 8300, "gain_db": 0.0})
        saved = [rec.feed_frame(frame(), t) for t in (10.0, 10.1, 10.25, 10.3, 10.5)]
        self.assertEqual(saved, [True, False, True, False, True])
        rec.feed_text("CKS\n")                                    # 끊긴 줄을 이어 읽는다: 물건 없음
        self.assertTrue(rec.feed_frame(frame(), 10.8))
        files = sorted(self.out.glob("*.png"))
        self.assertEqual([f.name for f in files], ["4tank-blue_%06d.png" % i for i in (1, 2, 3, 4)])
        first = json.loads(files[0].with_suffix(".json").read_text(encoding="utf-8"))
        self.assertEqual({k: first[k] for k in META}, META)
        self.assertEqual((first["seq"], first["width"], first["height"]), (1, 8, 6))
        self.assertEqual(first["objects"][0]["name"], "BLUE")
        self.assertEqual(first["objects"][0]["shape"]["px"], 3920.0)
        self.assertEqual(first["exposure_us"], 8300)
        last = json.loads(files[-1].with_suffix(".json").read_text(encoding="utf-8"))
        self.assertEqual(last["objects"], [])
        self.assertEqual(rec.summary(), {"saved": 4, "one_object": 3})

    def test_numbering_continues_and_frame_before_blocks_is_kept_as_unknown(self):
        self.out.mkdir(parents=True)
        (self.out / "4tank-blue_000007.png").write_bytes(b"")
        rec = cs.Recorder(self.out, META, every=0.2)
        self.assertTrue(rec.feed_frame(frame(), 1.0))
        meta = json.loads((self.out / "4tank-blue_000008.json").read_text(encoding="utf-8"))
        self.assertIsNone(meta["objects"])                        # 아직 BLOCKS 줄을 못 받았다
        self.assertEqual(rec.summary(), {"saved": 1, "one_object": 0})

    def test_board_error_lines_are_returned(self):
        rec = cs.Recorder(self.out, META, every=0.2)
        self.assertEqual(rec.feed_text("Traceback (most recent call last):\n"), ["Traceback (most recent call last):"])


class PartRecordTest(unittest.TestCase):
    def test_fills_model_type_color_keeps_finish(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "NG-4tank-yellow.json"
            path.write_text(json.dumps({"part_id": "NG-4tank-yellow", "type": None, "color": None,
                                        "finish": "gloss", "made": "", "defects": [], "note": ""}), encoding="utf-8")
            cs.update_part_record(path, "NG-4tank-yellow", "4_tank", "yellow", ng=True)
            rec = json.loads(path.read_text(encoding="utf-8"))
            self.assertEqual((rec["model"], rec["type"], rec["color"], rec["finish"], rec["ng"]),
                             ("4_tank", "cowl", "yellow", "gloss", True))
            other = Path(tmp) / "M1-red.json"
            cs.update_part_record(other, "M1-red", "M1", "red", ng=False)
            rec = json.loads(other.read_text(encoding="utf-8"))
            self.assertEqual((rec["type"], rec["finish"], rec["ng"]), ("muffler", None, False))


class FakeCam:
    """줄과 화면을 차례로 내준다. read_frame이 IOError를 한 번 내도 계속 돈다."""

    def __init__(self):
        self.texts = ["색 찾기: 노출 8300 us, 게인 -0.0 dB\n", "BLOCKS BLUE@205,183;px=3920\n"]
        self.calls = 0

    def read_stdout(self):
        return self.texts.pop(0) if self.texts else ""

    def read_frame(self):
        self.calls += 1
        if self.calls == 2:
            raise IOError("답이 덜 왔다")
        return frame()


class RunTest(unittest.TestCase):
    def test_run_for_seconds_with_fake_clock(self):
        clock = {"t": 0.0}

        def now():
            return clock["t"]

        def sleep(dt):
            clock["t"] += 0.05

        with tempfile.TemporaryDirectory() as tmp:
            rec = cs.Recorder(Path(tmp) / "p", META, every=0.2)
            messages = cs.run(FakeCam(), rec, seconds=1.0, now=now, sleep=sleep)
            self.assertIn("색 찾기: 노출 8300 us, 게인 -0.0 dB", messages)
            self.assertGreaterEqual(rec.summary()["saved"], 4)
            self.assertLessEqual(rec.summary()["saved"], 6)


if __name__ == "__main__":
    unittest.main()
