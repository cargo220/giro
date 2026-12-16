import unittest

import numpy as np

import panel_judge as pj


def scene(color=(40, 40, 220), shape="L", shift=(0, 0), blob=None):
    """벨트(어두운 회색) 위 색 패널 하나와 그 위 하얀 띠. BGR 320×240."""
    img = np.full((240, 320, 3), 45, np.uint8)
    y0, x0 = 80 + shift[0], 150 + shift[1]
    if shape == "L":
        img[y0:y0 + 70, x0:x0 + 30] = color
        img[y0 + 40:y0 + 70, x0:x0 + 80] = color
    else:                                   # 좌우를 뒤집은 L(윤곽이 다른 짝)
        img[y0:y0 + 70, x0 + 50:x0 + 80] = color
        img[y0 + 40:y0 + 70, x0:x0 + 80] = color
    img[y0 + 48:y0 + 54, x0 + 5:x0 + 75] = 235          # 링 반사 띠
    if blob:
        by, bx = blob
        img[y0 + by:y0 + by + 5, x0 + bx:x0 + bx + 5] = 240
    return img


class ReflectionTest(unittest.TestCase):
    def test_color_does_not_matter(self):
        red = pj.reflection(scene((40, 40, 220)))
        blue = pj.reflection(scene((220, 60, 30)))
        self.assertIsNotNone(red)
        self.assertLess(float(np.abs(red.refl - blue.refl).max()), 0.05)   # 하얀 반사만 남는다

    def test_highlight_is_inside_panel(self):
        r = pj.reflection(scene())
        self.assertGreater(float(r.refl.max()), 0.8)                         # 띠가 패널 영역 안으로 들어온다

    def test_ignores_object_off_belt(self):
        # 2026-12-16 15:19부터 화면 왼쪽 위 탁자에 파란 물건이 놓여, 그것을 가장 큰 색 덩어리로 잡아 패널 대신 썼다
        img = scene()
        img[0:30, 50:200] = (200, 80, 20)
        r = pj.reflection(img)
        self.assertGreater(r.center[1], 60)                                    # 벨트 위 패널을 잡는다

    def test_no_panel(self):
        self.assertIsNone(pj.reflection(np.full((240, 320, 3), 45, np.uint8)))


class CompareTest(unittest.TestCase):
    def test_same_and_shifted_are_close(self):
        a = pj.reflection(scene())
        self.assertLess(pj.compare(a, pj.reflection(scene()))[0], 0.02)
        self.assertLess(pj.compare(a, pj.reflection(scene(shift=(2, -2))))[0], 0.05)   # 놓임 ±3 px는 맞춰 본다

    def test_extra_highlight_scores_high(self):
        a = pj.reflection(scene())
        dent = pj.reflection(scene(blob=(15, 10)))                             # 띠 밖에 생긴 반사(찍힘)
        self.assertGreater(pj.compare(dent, a)[0], 0.3)

    def test_tilted_panel_is_rotated_back(self):
        # 2026-12-16 파랑 부메랑이 노랑보다 10~16° 기울어 놓여 윤곽 겹침이 0.6~0.7이었다. 회전까지 맞추면 0.8을 넘었다
        import cv2
        img = scene()
        M = cv2.getRotationMatrix2D((190.0, 115.0), 12.0, 1.0)
        tilted = cv2.warpAffine(img, M, (320, 240), borderValue=(45, 45, 45))
        a, b = pj.reflection(tilted), pj.reflection(img)
        c = pj.compare(a, b)
        self.assertIsNotNone(c)
        self.assertGreaterEqual(c[1], pj.MIN_IOU)
        self.assertLess(c[0], 0.3)
        self.assertGreater(abs(c[4]), 5)                                       # 돌려 맞춘 각도

    def test_other_outline_is_not_compared(self):
        a = pj.reflection(scene((40, 40, 220), "L"))
        b = pj.reflection(scene((40, 40, 220), "J"))
        self.assertIsNone(pj.compare(a, b))                                    # 윤곽 겹침이 MIN_IOU 아래


class VerdictTest(unittest.TestCase):
    def test_threshold_and_verdict(self):
        thr = pj.threshold([0.30, 0.40, 0.35])
        self.assertAlmostEqual(thr, 0.40 * pj.MARGIN)
        self.assertEqual(pj.verdict(0.60, thr), "ng")
        self.assertEqual(pj.verdict(0.30, thr), "ok")
        self.assertEqual(pj.verdict(None, thr), "no_ref")
        self.assertIsNone(pj.threshold([]))
        self.assertEqual(pj.verdict(0.5, None), "no_ref")

    def test_run_score_takes_best_ref_then_worst_frame(self):
        a = pj.reflection(scene())
        dent = pj.reflection(scene(blob=(15, 10)))
        test = [pj.Frame(0.0, "f1", a), pj.Frame(1.0, "f2", dent)]
        refs = {"r1": [pj.Frame(0.2, "g1", a), pj.Frame(1.1, "g2", a)]}
        per = pj.frame_scores(test, refs)
        self.assertEqual([p["file"] for p in per], ["f1", "f2"])
        self.assertGreater(pj.run_score(per), 0.3)
        self.assertEqual(pj.frame_scores(test, {"r1": [pj.Frame(9.0, "g9", a)]}), [])   # 1.5 mm 안에 정상품 사진이 없다


class LiveJudgeTest(unittest.TestCase):
    """셀에서 쓰는 빠른 판정(2026-12-16 Lee: 판정해 불량은 basket_ng). 판정은 evaluate와 같아야 한다."""

    def test_fast_judge_matches_full_scores(self):
        a = pj.reflection(scene())
        dent = pj.reflection(scene(blob=(15, 10)))
        refs = {"r1": [pj.Frame(float(i), "g%d" % i, a) for i in range(20)],
                "r2": [pj.Frame(float(i), "h%d" % i, a) for i in range(20)]}
        normal = [pj.Frame(float(i), "f%d" % i, a) for i in range(12)]
        bad = normal[:5] + [pj.Frame(5.0, "bad", dent)] + normal[6:]
        thr = 0.1
        ok = pj.fast_judge(normal, refs, thr)
        self.assertEqual(ok["verdict"], "ok")
        self.assertEqual(ok["compared"], 12)
        ng = pj.fast_judge(bad, refs, thr)
        self.assertEqual(ng["verdict"], "ng")
        self.assertEqual(ng["frame"]["file"], "bad")                   # 넘는 사진에서 바로 멈춘다
        self.assertEqual(ng["compared"], 6)
        full = pj.run_score(pj.frame_scores(bad, refs))
        self.assertEqual(pj.verdict(full, thr), "ng")                  # 전부 견준 판정과 같다
        few = pj.fast_judge(normal[:3], refs, thr)
        self.assertEqual(few["verdict"], "unknown")                    # 견준 사진이 MIN_COMPARED 아래
        none = pj.fast_judge(normal, {"r1": [pj.Frame(99.0, "far", a)]}, thr)
        self.assertEqual((none["verdict"], none["compared"]), ("unknown", 0))   # 같은 벨트 위치 정상품이 없다

    def test_shape_of(self):
        self.assertEqual(pj.shape_of("4_tank"), "H")
        self.assertEqual(pj.shape_of("rear_blue"), "shield")
        self.assertEqual(pj.shape_of("rear_green"), "shield")
        self.assertEqual(pj.shape_of("boomerang_yellow"), "boomerang")
        self.assertEqual(pj.shape_of("u_shape"), "U")
        self.assertEqual(pj.shape_of("NG-4_tank"), "H")                  # NG 이름은 모양만 본다
        self.assertIsNone(pj.shape_of("cyl"))
        self.assertIsNone(pj.shape_of(None))

    def test_judge_skips_shape_without_threshold(self):
        j = pj.Judge(path="/nonexistent")
        self.assertEqual(j.judge_dir("/nowhere", "U")["verdict"], "none")
        self.assertEqual(j.judge_dir("/nowhere", None)["verdict"], "none")


if __name__ == "__main__":
    unittest.main()
