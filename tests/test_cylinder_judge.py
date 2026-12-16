import unittest

import cylinder_judge as cj


class AngleRuleTest(unittest.TestCase):
    """판정이 쓰는 둘레 각도 규칙: 가장 크게 빈 각도와, 이웃해 이어서 기준을 넘은 장 수."""

    def test_max_gap(self):
        self.assertEqual(cj.max_gap([0.0]), 360.0)
        self.assertAlmostEqual(cj.max_gap([i * 15.0 for i in range(24)]), 15.0)
        self.assertAlmostEqual(cj.max_gap([350.0, 10.0, 180.0]), 170.0)          # 10 → 180
        stalled = [i * 6.4 for i in range(57) if not 20 <= i < 26]               # 카메라가 멈춰 6장(38°) 빠짐
        self.assertGreater(cj.max_gap(stalled), cj.MAX_GAP_DEG)

    def test_over_streak(self):
        angles = [i * 7.5 for i in range(48)]
        over = [False] * 48
        self.assertEqual(cj.over_streak(angles, over, 20.0), 0)
        over[10] = True
        self.assertEqual(cj.over_streak(angles, over, 20.0), 1)                  # 한 장만: 헛경보
        over[11] = over[12] = True
        self.assertEqual(cj.over_streak(angles, over, 20.0), 3)
        wrap = [False] * 48
        wrap[47] = wrap[0] = True                                                # 352.5°와 0°는 이웃
        self.assertEqual(cj.over_streak(angles, wrap, 20.0), 2)
        apart = [0.0, 40.0, 80.0]
        self.assertEqual(cj.over_streak(apart, [True, True, False], 20.0), 1)    # 각도가 멀면 이웃이 아니다
        self.assertEqual(cj.over_streak([5.0, 5.0], [True, True], 20.0), 2)
        # 두 바퀴가 섞여도 찍힌 순서로 센다: 각도순이면 둘째 바퀴 장(3°, 9°)이 끼어 이어짐이 끊겼다
        two = [0.0, 6.4, 12.8, 19.2, 3.0, 9.0]
        self.assertEqual(cj.over_streak(two, [True, True, True, False, False, False], 20.0), 3)

    def test_last_lap(self):
        frames = [{"d": i * 2.0} for i in range(100)]                           # 198 mm, 1.75바퀴
        keep, cut = cj.last_lap(frames, rev_mm=113.1, margin_mm=10.0)
        self.assertEqual(keep[-1]["d"], 198.0)
        self.assertLessEqual(keep[-1]["d"] - keep[0]["d"], 123.1)
        self.assertEqual(cut + len(keep), 100)
        back = [{"d": float(d)} for d in list(range(0, 42, 2)) + list(range(38, -86, -2))]   # 앞으로 40, 뒤로 −84
        keep, cut = cj.last_lap(back, rev_mm=113.1, margin_mm=10.0)
        ds = [f["d"] for f in keep]
        self.assertEqual((min(ds), keep[-1]["d"]), (-84.0, -84.0))
        self.assertLessEqual(max(ds) - min(ds), 123.1)
        dataset = [{"d": None}, {"d": None}]                                    # 촬영 도구 바퀴는 그대로
        self.assertEqual(cj.last_lap(dataset), (dataset, 0))


class InspectDirTest(unittest.TestCase):
    """라인 검사 폴더 읽기: 한 바퀴 거리(rev_mm)로 각도를 세고, meta가 없거나 읽지 못하는 장은 뺀다."""

    def test_rev_mm_and_skips(self):
        import json
        import tempfile
        from pathlib import Path
        import cv2
        import numpy as np
        import cylinder_ad as ad
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            img = np.zeros((8, 8, 3), np.uint8)
            for k in range(1, 5):
                cv2.imwrite(str(d / ("frame-%04d.png" % k)), img)
            (d / "frame-0005.png").write_bytes(b"\x89PNG")                     # 쓰다 만 그림
            (d / "meta.jsonl").write_text("".join(json.dumps({"file": "frame-%04d.png" % k, "d": 30.0 * (k - 1)}) + "\n"
                                                  for k in (1, 2, 3, 5)))       # 4번은 meta가 아직 없다
            frames = ad.read_inspect_dir(d, rev_mm=120.0)
            self.assertEqual([f["name"] for f in frames], ["frame-0001.png", "frame-0002.png", "frame-0003.png"])
            self.assertAlmostEqual(frames[1]["angle"], 90.0)                    # 30 / 120 × 360
            self.assertAlmostEqual(ad.read_inspect_dir(d)[1]["angle"], 30.0 / ad.REV_MM * 360.0)


class OverVerdictTest(unittest.TestCase):
    """2026-12-16 현장: 초록 정상(150814)과 노랑 NG-M1(154219)이 둘 다 1.17배·이웃 2장으로 같았다. 장 수로는 못 가르니
    이웃 2장 규칙을 두고, 정상품이 기준 가까이 오는 M2·M3 기준값을 현장 정상품으로 올린다(threshold_scale)."""

    def test_rules(self):
        v = cj.over_verdict
        self.assertEqual(cj.NEED_ADJACENT, 2)
        self.assertEqual(v(0, 0), ("ok", False))
        self.assertEqual(v(2, 2), ("ng", False))          # 노랑 NG-M1 154219: 이웃 2장
        self.assertEqual(v(1, 1), ("ok", False))          # 한 장만 따로: 흩어진 헛경보(빨강 151006)
        self.assertEqual(v(2, 1), ("ok", False))
        self.assertEqual(v(10, 3), ("ng", False))
        self.assertEqual(v(4, 1), ("unknown", True))      # 여럿 넘었는데 붙어 있지 않다: 한 바퀴 더

    def test_field_scale(self):
        import json, os, tempfile, argparse
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "cylinder.json")
            with open(path, "w") as f:
                json.dump({"cam1": {"threshold_scale": {"M2": 1.3}}}, f)
            args = argparse.Namespace(camera="cam1", config=path)
            self.assertEqual(cj.field_scale(args, "M2"), 1.3)
            self.assertEqual(cj.field_scale(args, "M1"), 1.0)
            self.assertEqual(cj.field_scale(argparse.Namespace(camera="cam1", config=os.path.join(tmp, "x.json")), "M2"), 1.0)


if __name__ == "__main__":
    unittest.main()
