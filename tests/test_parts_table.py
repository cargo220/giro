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

    def test_color_narrows_candidates(self):
        t = self.table()
        kind, _, ranked = pt.classify(t, "RED", FENDER)
        self.assertEqual(kind, "6_fender")
        self.assertEqual([k for _, k in ranked], ["6_fender"])        # 빨강은 6_fender만 후보
        kind, why, _ = pt.classify(t, "GREEN", FENDER)
        self.assertIsNone(kind)
        self.assertIn("GREEN", why)
        kind, _, ranked = pt.classify(t, "OBJ", FENDER)               # 색이 없으면 모두 후보
        self.assertEqual(kind, "6_fender")
        self.assertEqual(len(ranked), 4)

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
