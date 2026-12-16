import random
import tempfile
import unittest
from pathlib import Path

import parts_table as pt


def samples(base, n=15, jitter=0.01, seed=0):
    """base 모양 값 둘레로 흔들린 n장."""
    rnd = random.Random(seed)
    return [{k: v * (1 + rnd.uniform(-jitter, jitter)) for k, v in base.items()} for _ in range(n)]


# 화면 크기가 거의 같은 세 종류(2_middle, 3_under, 6_fender)를 채움으로 가른다고 본 값
MIDDLE = {"w": 110, "h": 48, "px": 3300, "M": 112, "m": 47, "sol": 0.72, "den": 0.63, "per": 420}
UNDER = {"w": 110, "h": 47, "px": 3600, "M": 112, "m": 46, "sol": 0.80, "den": 0.70, "per": 380}
FENDER = {"w": 112, "h": 50, "px": 4600, "M": 114, "m": 50, "sol": 0.95, "den": 0.82, "per": 330}
CYL = {"w": 117, "h": 42, "px": 4245, "M": 113, "m": 38, "sol": 0.96, "den": 0.87, "per": 520}


class PartsTableTest(unittest.TestCase):
    def table(self):
        t = {"parts": {}}
        t = pt.learn(t, "2_middle_R", "BLUE", samples(MIDDLE, seed=1))
        t = pt.learn(t, "3_under_L", "BLUE", samples(UNDER, seed=2))
        t = pt.learn(t, "6_fender", "RED", samples(FENDER, seed=3))
        t = pt.learn(t, "cylinder", "BLUE", samples(CYL, seed=4), pick="pick_cyl", place="roller")
        return t

    def test_learn_defaults(self):
        t = self.table()
        e = t["parts"]["3_under_L"]
        self.assertEqual((e["color"], e["pick"], e["place"], e["samples"]), ("BLUE", "pick_3_under_L", "poly_drop", 15))
        self.assertEqual(t["parts"]["cylinder"]["place"], "roller")
        self.assertNotIn("rot", e["shape"])
        # 다시 가르쳐도 고친 집는·놓는 자리는 남는다
        t["parts"]["3_under_L"]["place"] = "poly_drop_2"
        t2 = pt.learn(t, "3_under_L", "BLUE", samples(UNDER, seed=5))
        self.assertEqual(t2["parts"]["3_under_L"]["place"], "poly_drop_2")
        with self.assertRaises(ValueError):
            pt.learn(t, "x", "BLUE", [])

    def test_classify_same_size_by_shape(self):
        t = self.table()
        for base, want in ((MIDDLE, "2_middle_R"), (UNDER, "3_under_L"), (CYL, "cylinder")):
            for s in samples(base, n=5, jitter=0.015, seed=9):
                kind, why, ranked = pt.classify(t, "BLUE", s)
                self.assertEqual(kind, want, (why, ranked[:2]))

    def test_shape_first_color_breaks_ties(self):
        # 2026-12-15 Lee: 형태로 먼저 고르고 색은 덧붙여 본다. 색으로 먼저 거르면 가르치지 않은 색의 같은 모양을 못 알아봤다.
        t = self.table()
        kind, _, ranked = pt.classify(t, "RED", FENDER)
        self.assertEqual(kind, "6_fender")
        self.assertEqual(len(ranked), 4)                              # 색과 상관없이 모두 견준다
        self.assertEqual(pt.classify(t, "GREEN", FENDER)[0], "6_fender")   # 가르치지 않은 색이어도 모양으로
        self.assertEqual(pt.classify(t, "OBJ", FENDER)[0], "6_fender")
        # 모양이 같은 종류가 색마다 있으면 색으로 가른다
        t2 = pt.learn(t, "6_fender_blue", "BLUE", samples(FENDER, seed=11))
        self.assertEqual(pt.classify(t2, "BLUE", FENDER)[0], "6_fender_blue")
        self.assertEqual(pt.classify(t2, "RED", FENDER)[0], "6_fender")
        # 그 모양의 어느 색과도 안 맞으면: 집기·놓기가 다르면 모름, 같으면 가장 가까운 것
        kind, why, _ = pt.classify(t2, "GREEN", FENDER)
        self.assertIsNone(kind)
        self.assertIn("헷갈린다", why)
        t3 = pt.set_spot(t2, "6_fender_blue", "pick", "pick_6_fender")
        self.assertIn(pt.classify(t3, "GREEN", FENDER)[0], ("6_fender", "6_fender_blue"))

    def test_taught_color_wins_over_slightly_closer_shape(self):
        # 원기둥 지문은 색끼리 가깝다(빨강↔노랑 1.5). 빨강 원기둥이 노랑 지문에 조금 더 가깝게 나와도 빨강으로 간다(판정 종류)
        t = self.table()
        yellow = dict(CYL, px=4400, sol=0.98)
        t = pt.learn(t, "cylinder_yellow", "YELLOW", samples(yellow, seed=12), pick="pick_cyl", place="roller")
        t = pt.set_judge(pt.set_judge(t, "cylinder", "M1"), "cylinder_yellow", "M3")
        between = {k: CYL[k] * 0.4 + yellow[k] * 0.6 for k in CYL}            # 노랑 쪽에 더 가깝다
        d = {k: dd for dd, k in pt.classify(t, "BLUE", between)[2]}
        self.assertLess(d["cylinder_yellow"], d["cylinder"])
        self.assertEqual(pt.classify(t, "BLUE", between)[0], "cylinder")
        self.assertEqual(pt.classify(t, "YELLOW", between)[0], "cylinder_yellow")
        self.assertEqual(pt.family("cylinder_yellow"), "cylinder")
        self.assertEqual((pt.family("rear_blue"), pt.family("4_tank"), pt.family("u_shape")), ("rear", "4_tank", "u_shape"))

    def test_shape_family_beats_color(self):
        # 2026-12-15 현장: 초록 방패(가르치지 않은 색)를 올렸더니 초록으로 가르친 부메랑으로 골랐다. 모양 종류가 먼저다
        shield = {"w": 78, "h": 64, "px": 3392, "M": 77, "m": 62, "sol": 0.71, "den": 0.67, "per": 304}
        boomer = {"w": 93, "h": 41, "px": 2157, "M": 96, "m": 40, "sol": 0.59, "den": 0.56, "per": 330}
        t = {"parts": {}}
        t = pt.learn(t, "rear_blue", "BLUE", samples(shield, seed=13))
        t = pt.learn(t, "boomerang_green", "GREEN", samples(boomer, seed=14))
        near_boomer = {k: shield[k] * 0.75 + boomer[k] * 0.25 for k in shield}   # 방패 쪽이지만 부메랑과도 아주 멀지는 않다
        d = {k: dd for dd, k in pt.classify(t, "GREEN", near_boomer)[2]}
        self.assertLess(d["rear_blue"], d["boomerang_green"])
        self.assertEqual(pt.classify(t, "GREEN", near_boomer)[0], "rear_blue")

    def test_unknown_and_ambiguous(self):
        t = self.table()
        kind, why, _ = pt.classify(t, "BLUE", {"w": 60, "h": 60, "px": 2000, "sol": 0.5})
        self.assertIsNone(kind)
        self.assertIn("멀다", why)
        mid = {k: (MIDDLE[k] + UNDER[k]) / 2 for k in MIDDLE}     # 두 종류 한가운데
        kind, why, _ = pt.classify(t, "BLUE", mid)
        self.assertIsNone(kind)
        self.assertIn("헷갈린다", why)
        self.assertEqual(pt.classify({"parts": {}}, "BLUE", MIDDLE)[1], "가르친 종류가 없다")

    def test_look_is_kept_and_shown(self):
        t = pt.set_look(self.table(), "6_fender", " 빨강 H 모양 ")
        self.assertEqual(t["parts"]["6_fender"]["look"], "빨강 H 모양")
        t2 = pt.learn(t, "6_fender", "RED", samples(FENDER, seed=7))    # 다시 가르쳐도 생김새는 남는다
        self.assertEqual(pt.name_with_look(t2, "6_fender"), "6_fender(빨강 H 모양)")
        self.assertIn("생김새: 빨강 H 모양", pt.describe(t2))
        self.assertEqual(pt.name_with_look(t2, "3_under_L"), "3_under_L")
        self.assertNotIn("look", pt.set_look(t2, "6_fender", "")["parts"]["6_fender"])
        with self.assertRaises(ValueError):
            pt.set_look(t2, "9_none", "x")

    def test_share_pick_spot(self):
        t = pt.set_spot(self.table(), "6_fender", "pick", "pick_2_middle_R")   # 집는 점이 같은 종류와 자세를 같이 쓴다
        self.assertEqual(t["parts"]["6_fender"]["pick"], "pick_2_middle_R")
        t2 = pt.learn(t, "6_fender", "RED", samples(FENDER, seed=8))
        self.assertEqual(t2["parts"]["6_fender"]["pick"], "pick_2_middle_R")   # 다시 가르쳐도 남는다
        self.assertEqual(pt.set_spot(t2, "6_fender", "place", "poly_drop_2")["parts"]["6_fender"]["place"], "poly_drop_2")
        for bad in (("9_none", "pick", "x"), ("6_fender", "drop", "x"), ("6_fender", "pick", " ")):
            with self.assertRaises(ValueError):
                pt.set_spot(t2, *bad)

    def test_judge_type_is_kept_and_shown(self):
        # 노란 NG-M1을 색으로 종류를 고르면 M3 기준이 되어 불량을 놓쳤다(2026-12-15). 원기둥 색마다 판정 종류를 적는다.
        t = pt.set_judge(self.table(), "6_fender", " M1 ")
        self.assertEqual(t["parts"]["6_fender"]["judge_type"], "M1")
        t2 = pt.learn(t, "6_fender", "RED", samples(FENDER, seed=9))    # 다시 가르쳐도 남는다
        self.assertEqual(t2["parts"]["6_fender"]["judge_type"], "M1")
        self.assertIn("판정 M1", pt.describe(t2))
        self.assertNotIn("judge_type", pt.set_judge(t2, "6_fender", "none")["parts"]["6_fender"])
        for bad in (("9_none", "M1"), ("6_fender", " ")):
            with self.assertRaises(ValueError):
                pt.set_judge(t2, *bad)

    def test_save_load(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "parts.json"
            self.assertEqual(pt.load(p), {"parts": {}})
            pt.save(self.table(), p)
            self.assertIn("3_under_L", pt.load(p)["parts"])
            self.assertIn("pick_3_under_L", pt.describe(pt.load(p)))


if __name__ == "__main__":
    unittest.main()
