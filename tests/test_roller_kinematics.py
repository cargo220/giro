import json
import math
import tempfile
import unittest
from pathlib import Path

import roller_kinematics as rk

CAD = {"roller_diameter_mm": 15.0, "cylinder_diameter_mm": 36.0, "axis_spacing_mm": 31.0, "slip": 0.0}


class GeometryTest(unittest.TestCase):
    def test_cad_geometry(self):
        g = rk.Geometry.from_dict(CAD)
        self.assertAlmostEqual(g.center_height_mm, math.sqrt(25.5 ** 2 - 15.5 ** 2), places=6)
        self.assertAlmostEqual(g.center_height_mm, 20.25, places=1)          # 조립 파일의 자리와 같다
        self.assertAlmostEqual(g.belt_clearance_mm, g.center_height_mm - 18.0 + 7.5, places=6)
        self.assertAlmostEqual(g.contact_angle_deg, math.degrees(math.atan2(15.5, g.center_height_mm)), places=6)
        self.assertAlmostEqual(g.mm_per_turn, math.pi * 36.0, places=6)
        self.assertAlmostEqual(g.mm_per_degree, math.pi * 36.0 / 360.0, places=6)

    def test_invalid_geometry(self):
        cases = [
            (dict(CAD, axis_spacing_mm=60.0), "빠진다"),          # 축이 너무 멀어 원기둥이 사이로 빠진다
            (dict(CAD, axis_spacing_mm=14.0), "롤러끼리"),
            (dict(CAD, roller_diameter_mm=0.0), "0보다"),
            (dict(CAD, slip=1.0), "slip"),
            (dict(CAD, cylinder_diameter_mm=80.0, axis_spacing_mm=90.0), "벨트에 닿는다"),
        ]
        for spec, word in cases:
            with self.assertRaises(ValueError) as ctx:
                rk.Geometry.from_dict(spec)
            self.assertIn(word, str(ctx.exception))


class MotionTest(unittest.TestCase):
    def setUp(self):
        self.g = rk.Geometry.from_dict(CAD)

    def test_one_turn(self):
        m = rk.motion(self.g, math.pi * 36.0)
        self.assertAlmostEqual(m["cylinder_deg"], -360.0, places=6)        # 롤러와 반대로 돈다
        self.assertAlmostEqual(m["cylinder_turns"], -1.0, places=6)
        self.assertAlmostEqual(m["roller_deg"], math.degrees(math.pi * 36.0 / 7.5), places=6)

    def test_roller_diameter_does_not_change_cylinder_angle(self):
        other = rk.Geometry.from_dict(dict(CAD, roller_diameter_mm=20.0))
        self.assertAlmostEqual(rk.motion(other, 50.0)["cylinder_deg"], rk.motion(self.g, 50.0)["cylinder_deg"], places=9)

    def test_slip_reduces_cylinder_angle(self):
        g = rk.Geometry.from_dict(dict(CAD, slip=0.1))
        self.assertAlmostEqual(rk.motion(g, math.pi * 36.0)["cylinder_deg"], -324.0, places=6)

    def test_belt_for_cylinder(self):
        self.assertAlmostEqual(rk.belt_for_cylinder(self.g, 30.0), -math.radians(30.0) * 18.0, places=6)
        self.assertAlmostEqual(rk.motion(self.g, rk.belt_for_cylinder(self.g, 45.0))["cylinder_deg"], 45.0, places=6)


class TrackerTest(unittest.TestCase):
    def test_tracks_from_first_position_and_resets(self):
        t = rk.Tracker(rk.Geometry.from_dict(CAD))
        self.assertEqual(t.update(10.0)["belt_mm"], 0.0)
        m = t.update(10.0 + math.pi * 36.0 / 12.0)
        self.assertAlmostEqual(m["cylinder_deg"], -30.0, places=6)
        t.reset()
        self.assertEqual(t.update(t.position)["belt_mm"], 0.0)


class ConfigTest(unittest.TestCase):
    def test_defaults_when_missing_and_file_overrides(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "roller.json"
            self.assertEqual(rk.load(path)["cylinder_diameter_mm"], rk.DEFAULTS["cylinder_diameter_mm"])
            path.write_text(json.dumps({"cylinder_diameter_mm": 40.0}))
            cfg = rk.load(path)
            self.assertEqual(cfg["cylinder_diameter_mm"], 40.0)
            self.assertEqual(cfg["roller_diameter_mm"], rk.DEFAULTS["roller_diameter_mm"])

    def test_repo_config_is_valid(self):
        rk.Geometry.from_dict(rk.load())


if __name__ == "__main__":
    unittest.main()
