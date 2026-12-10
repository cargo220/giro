import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "launch"))
import line_parts  # noqa: E402

DEV = {"controllers": {"ctrl1": {"port": "/dev/a"}, "ctrl2": {"port": "/dev/b"}},
       "cameras": {"cam1": {"port": "/dev/c"}, "cam2": {"port": "/dev/d"}},
       "lines": {"line1": {"namespace": "", "controller": "ctrl1", "camera": "cam1", "params": "config/line.yaml"},
                 "line2": {"namespace": "line2", "controller": "ctrl2", "camera": "cam2", "params": "config/line2.yaml"}}}
ARMS = {"arms": {"arm1": {"controller": "ctrl1"}, "arm2": {"controller": "ctrl2"}}}
OPTS = {"belt_mode": "exbox", "belt_port": "", "address": "10", "pause_sec": "0.0", "auto": "false",
        "camera": "true", "cam_port": "", "image_view": "true", "arms": "true"}


class LinePartsTest(unittest.TestCase):
    def test_exbox_line_uses_cell_node_with_arm(self):
        nodes = {n["name"]: n for n in line_parts.describe("line2", OPTS, DEV, ARMS)}
        cell = nodes["cell_line2"]
        self.assertEqual((cell["script"], cell["namespace"]), ("cell_node.py", "line2"))
        self.assertIn(("controller", "ctrl2"), cell["params"])
        self.assertIn(("arm", "arm2"), cell["params"])
        self.assertIn(("line", "line2"), cell["params"])
        self.assertEqual(set(nodes), {"cell_line2", "block_bridge_line2", "line_controller_line2", "image_view_line2"})

    def test_arms_false_and_ms4220(self):
        cell = line_parts.describe("line1", dict(OPTS, arms="false"), DEV, ARMS)[0]
        self.assertIn(("arm", "none"), cell["params"])
        self.assertEqual(line_parts.describe("line1", dict(OPTS, belt_mode="ms4220"), DEV, ARMS)[0]["script"],
                         "conveyor_node.py")

    def test_camera_and_image_view_off(self):
        names = {n["name"] for n in line_parts.describe("line1", dict(OPTS, camera="false", image_view="false"),
                                                        DEV, ARMS)}
        self.assertEqual(names, {"cell_line1", "line_controller_line1"})

    def test_line_params_reach_namespaced_controller(self):
        # --params-file는 /line2/line_controller에 안 맞아 기본값으로 돌았다. 값을 -p로 하나씩 넘긴다.
        nodes = {n["name"]: n for n in line_parts.describe("line2", OPTS, DEV, ARMS)}
        lc = nodes["line_controller_line2"]
        self.assertNotIn("--params-file", lc["extra"])
        params = dict(lc["params"])
        self.assertEqual(params["axis"], '"x"')                  # 따옴표: YAML에서 y·x가 다른 값으로 읽히지 않게
        self.assertEqual(params["camera_direction"], "1")
        self.assertEqual(params["auto"], "false")
        line1 = dict({n["name"]: n for n in line_parts.describe("line1", OPTS, DEV, ARMS)}["line_controller_line1"]["params"])
        self.assertEqual((line1["axis"], line1["center_y"], line1["px_per_mm"]), ('"y"', "193.0", "-1.28"))

    def test_detect_obj_picks_camera_obj(self):
        nodes = {n["name"]: n for n in line_parts.describe("line1", dict(OPTS, detect="obj"), DEV, ARMS)}
        script = dict(nodes["block_bridge_line1"]["params"])["script"]
        self.assertTrue(script.endswith("camera-obj.py"))
        nodes = {n["name"]: n for n in line_parts.describe("line1", dict(OPTS, detect="color"), DEV, ARMS)}
        self.assertTrue(dict(nodes["block_bridge_line1"]["params"])["script"].endswith("camera-color.py"))
        with self.assertRaises(RuntimeError):
            line_parts.describe("line1", dict(OPTS, detect="x"), DEV, ARMS)


if __name__ == "__main__":
    unittest.main()
