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
        self.assertEqual(line1["axis"], '"y"')                       # 문자열은 따옴표를 붙여 넘긴다
        self.assertEqual(float(line1["px_per_mm"]), __import__("yaml").safe_load(
            open(line_parts.ROOT / "config/line.yaml"))["line_controller"]["ros__parameters"]["px_per_mm"])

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


class InspectRecordTest(unittest.TestCase):
    """inspect:=true면 롤러 검사(roller_inspect)가 켜진 라인에 inspect_record.py를 같이 띄운다."""

    def test_inspect_true_adds_recorder_on_roller_line(self):
        nodes = {n["name"]: n for n in line_parts.describe("line1", dict(OPTS, inspect="true"), DEV, ARMS)}
        rec = nodes["inspect_record_line1"]
        self.assertEqual(rec["script"], "inspect_record.py")
        self.assertFalse(rec["ros"])                     # 자기 인자를 argparse로 읽어 --ros-args를 붙이지 않는다
        self.assertEqual(rec["extra"][:2], ["--line", "line1"])
        self.assertIn("--rev-mm", rec["extra"])          # 라인 설정의 rev_mm을 같이 쓴다

    def test_inspect_off_or_camera_off_or_no_roller_line(self):
        import tempfile
        names = lambda line, opts, dev=DEV: {n["name"] for n in line_parts.describe(line, opts, dev, ARMS)}
        self.assertNotIn("inspect_record_line1", names("line1", OPTS))
        self.assertNotIn("inspect_record_line1", names("line1", dict(OPTS, inspect="true", camera="false")))
        with tempfile.TemporaryDirectory() as d:
            plain = Path(d) / "plain.yaml"
            plain.write_text("line_controller:\n  ros__parameters:\n    axis: \"x\"\n")
            dev = {**DEV, "lines": {**DEV["lines"], "line2": dict(DEV["lines"]["line2"], params=str(plain))}}
            self.assertNotIn("inspect_record_line2", names("line2", dict(OPTS, inspect="true"), dev))
            self.assertEqual(line_parts.inspect_lines(["line1", "line2"], dev), ["line1"])

    def test_sweep_line_gets_recorder(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            sweep = Path(d) / "sweep.yaml"
            sweep.write_text("line_controller:\n  ros__parameters:\n    axis: \"x\"\n    sweep_inspect: true\n")
            dev = {**DEV, "lines": {**DEV["lines"], "line2": dict(DEV["lines"]["line2"], params=str(sweep))}}
            nodes = {n["name"]: n for n in line_parts.describe("line2", dict(OPTS, inspect="true"), dev, ARMS)}
            rec = nodes["inspect_record_line2"]
            self.assertEqual(rec["extra"][:2], ["--line", "line2"])
            # 2026-12-16 Lee: 평소에는 사진을 모으지 않는다. 판정용 폴더에 찍고 가장 최근 몇 개만 남긴다
            self.assertTrue(rec["extra"][rec["extra"].index("--out") + 1].endswith("state/panel_live"))
            self.assertEqual(rec["extra"][rec["extra"].index("--keep") + 1], str(line_parts.LIVE_KEEP))
            self.assertNotIn("--rev-mm", rec["extra"])
            sweep.write_text("line_controller:\n  ros__parameters:\n    sweep_inspect: true\n    sweep_save: true\n")
            nodes = {n["name"]: n for n in line_parts.describe("line2", dict(OPTS, inspect="true"), dev, ARMS)}
            rec = nodes["inspect_record_line2"]
            self.assertTrue(rec["extra"][rec["extra"].index("--out") + 1].endswith("dataset/sweep"))   # 자료 더 찍기
            self.assertNotIn("--keep", rec["extra"])
            self.assertEqual(line_parts.inspect_lines(["line1", "line2"], dev), ["line1", "line2"])
            self.assertNotIn("inspect_record_line2",
                             {n["name"] for n in line_parts.describe("line2", OPTS, dev, ARMS)})   # inspect:=false

    def test_plain_script_command_has_no_ros_args(self):
        rec = {"name": "inspect_record_line1", "script": "inspect_record.py", "namespace": "", "params": [],
               "extra": ["--line", "line1"], "ros": False}
        cmd = line_parts.command(rec)
        self.assertNotIn("--ros-args", cmd)
        self.assertEqual(cmd[-2:], ["--line", "line1"])
