import re
import unittest

import part_shapes as ps

LINE = "OBJ@198,163;px=3920;w=112;h=49;rot=4;el=0.55;den=0.71;sol=0.88;conv=0.92;rnd=0.40;per=330;M=114;m=50"
# line_controller_node.py, calib_arm.py, calibrate_belt.py가 쓰는 가운데만 읽는 식
BLOCK_RE = re.compile(r"([A-Z]+)@(-?\d+),(-?\d+)")


class ParseTest(unittest.TestCase):
    def test_parse_shape(self):
        (obj,) = ps.parse(LINE)
        self.assertEqual((obj["name"], obj["u"], obj["v"]), ("OBJ", 198, 163))
        self.assertEqual(obj["shape"]["px"], 3920.0)
        self.assertEqual(obj["shape"]["sol"], 0.88)
        self.assertEqual(obj["shape"]["M"], 114.0)
        self.assertEqual(len(obj["shape"]), 12)

    def test_two_objects_and_plain(self):
        objs = ps.parse(LINE + " OBJ@120,140 RED@10,20;px=200")
        self.assertEqual([(o["name"], o["u"], o["v"]) for o in objs], [("OBJ", 198, 163), ("OBJ", 120, 140), ("RED", 10, 20)])
        self.assertEqual(objs[1]["shape"], {})
        self.assertEqual(objs[2]["shape"], {"px": 200.0})
        self.assertEqual(ps.parse(""), [])

    def test_old_readers_still_read_center(self):
        # 모양 값을 붙여도 가운데만 읽는 쪽은 예전처럼 이름·u·v만 얻는다
        self.assertEqual(BLOCK_RE.findall(LINE + " OBJ@120,140"), [("OBJ", "198", "163"), ("OBJ", "120", "140")])

    def test_summarize(self):
        shapes = [{"px": 100.0, "sol": 0.8}, {"px": 110.0, "sol": 0.9}, {"px": 105.0}]
        out = ps.summarize(shapes)
        self.assertEqual(out["px"][0], 105.0)
        self.assertAlmostEqual(out["sol"][0], 0.85)
        self.assertGreater(out["px"][1], 0)
        self.assertEqual(ps.summarize([]), {})


if __name__ == "__main__":
    unittest.main()
