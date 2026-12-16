import json
import tempfile
import unittest
from pathlib import Path

from inspect_record import InspectRecorder

BUSY = {"active": True, "done": False, "range_mm": 0.0}


class InspectRecorderTest(unittest.TestCase):
    """롤러 검사 중이고 팔이 비켜 있을 때만, 벨트가 step_mm 움직일 때마다 한 장씩 찍고 각도를 적는다."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.saved = []
        self.t = [1000.0]
        self.rec = InspectRecorder(self.tmp.name, lambda path, img: self.saved.append(path),
                                   rev_mm=113.1, step_mm=2.0, clock=lambda: self.t[0])

    def tearDown(self):
        self.tmp.cleanup()

    def test_steps_and_angles(self):
        r = self.rec
        self.assertIsNone(r.on_frame("img", 0.0, None, False))                 # 검사 중이 아니면 안 찍는다
        self.assertIsNotNone(r.on_frame("img", 0.0, BUSY, False))
        self.assertIsNone(r.on_frame("img", 1.0, BUSY, False))                 # 2 mm 안 됨
        self.assertIsNone(r.on_frame("img", 5.0, BUSY, True))                  # 팔이 가리면 안 찍는다
        meta = r.on_frame("img", 28.3, BUSY, False)
        self.assertEqual(meta["file"], "frame-0002.png")
        self.assertAlmostEqual(meta["angle_deg"], 90.1, places=1)               # 28.3 / 113.1 × 360
        back = r.on_frame("img", -28.3, BUSY, False)                            # 뒤로 돌면 각도가 줄어든다
        self.assertAlmostEqual(back["angle_deg"], 269.9, places=1)
        lines = (r.run_dir / "meta.jsonl").read_text(encoding="utf-8").splitlines()
        self.assertEqual([json.loads(x)["file"] for x in lines], ["frame-0001.png", "frame-0002.png", "frame-0003.png"])

    def test_new_folder_per_cylinder(self):
        r = self.rec
        r.on_frame("img", 0.0, BUSY, False)
        first = r.run_dir
        r.on_frame("img", 10.0, dict(BUSY, done=True), False)                  # 한 바퀴 다 봄
        self.assertIsNone(r.run_dir)
        self.t[0] += 60
        r.on_frame("img", 200.0, BUSY, False)                                   # 다음 원기둥
        self.assertNotEqual(r.run_dir, first)
        self.assertEqual(Path(self.saved[-1]).name, "frame-0001.png")

    def test_keep_prunes_old_folders(self):
        # line2 판정용(state/panel_live): 사진을 모으지 않고 가장 최근 keep개 폴더만 남긴다(2026-12-16 Lee)
        other = Path(self.tmp.name) / "notes"
        other.mkdir()                                                           # 이 도구가 만들지 않은 폴더는 둔다
        r = InspectRecorder(self.tmp.name, lambda path, img: None, step_mm=1.0, clock=lambda: self.t[0], keep=2)
        made = []
        for run in range(4):
            r.on_frame("img", 0.0, dict(BUSY, run=run), False)
            made.append(r.run_dir)
            self.t[0] += 60
        left = sorted(p.name for p in Path(self.tmp.name).iterdir())
        self.assertEqual(left, sorted([made[2].name, made[3].name, "notes"]))

    def test_status_counts_photo_angles(self):
        r = self.rec
        self.assertEqual(r.status()["run"], None)
        busy = dict(BUSY, run=1)
        for k in range(60):                                                     # 2 mm마다 약 6.4°, 120 mm
            if 20 <= k < 26:
                r.on_frame("img", k * 2.0, busy, True)                          # 팔이 가려 안 찍은 38°
                continue
            r.on_frame("img", k * 2.0, busy, False)
        st = r.status()
        self.assertEqual((st["run"], st["open"]), (1, True))
        self.assertGreater(st["max_gap_deg"], 20.0)
        self.assertFalse(st["complete"])                                        # 벨트는 돌았지만 사진에 빈 곳
        for k in range(60, 100):                                                # 이어 돌아 빈 각도를 다시 지난다
            r.on_frame("img", k * 2.0, busy, False)
        self.assertTrue(r.status()["complete"])
        r.on_frame("img", 200.0, dict(busy, done=True), False)                  # 검사가 끝나도 폴더 상태는 남는다
        st = r.status()
        self.assertEqual((st["run"], st["open"], st["complete"]), (1, False, True))
        self.assertEqual(st["dir"], str(r.last_dir))

    def test_new_folder_when_run_changes(self):
        r = self.rec
        r.on_frame("img", 0.0, dict(BUSY, run=1), False)
        first = r.run_dir
        r.on_frame("img", 10.0, dict(BUSY, run=2), False)                      # 판정이 모름이라 한 바퀴 더(같은 초)
        self.assertNotEqual(r.run_dir, first)
        self.assertEqual((r.status()["run"], r.status()["frames"]), (2, 1))


if __name__ == "__main__":
    unittest.main()
