import copy
import json
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import arm_teleop
import mirobot as mb

POSES = {"rework": {"pose": {"x": 200.0, "y": 10.0, "z": 90.0, "a": 0.0, "b": 0.0, "c": 0.0},
                    "joints": {}, "d": 0.0}}


class FakeCtrl:
    def pop_messages(self):
        return []


class FakeArm:
    """메서드 호출만 기록하는 가짜 팔."""

    def __init__(self, name, z=100.0):
        self.name = name
        self.label = name
        self.ctrl = FakeCtrl()
        self.calls = []
        self.z = z

    def status(self):
        return {"state": "Idle", "joints": {"J%d" % i: 0.0 for i in range(1, 7)}, "d": 0.0,
                "pose": {"x": 198.0, "y": 0.0, "z": self.z, "a": 0.0, "b": 0.0, "c": 0.0}, "pump": 0}

    def goto(self, target, safe_z, feed):
        self.calls.append(("goto", target, safe_z, feed))
        return True

    def belt(self, mm):
        self.calls.append(("belt", mm))

    def jog(self, *args):
        self.calls.append(("jog",) + args)


class FakeTerm:
    def __init__(self, answer=""):
        self.said = []
        self.answer = answer

    def say(self, text):
        self.said.append(text)

    def ask(self, prompt):
        return self.answer


def cfg_with_two_arms():
    return {"feed_mm_min": 2000, "safe_z_mm": None, "z_min_mm": None,
            "arms": {"arm1": {"controller": "ctrl1"}, "arm2": {"controller": "ctrl2"}}}


class ToolsTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        root = Path(self.tmp.name)
        for target, value in (("mirobot.ARMS_CONFIG", root / "arms.json"),
                              ("arm_teleop.POSES", root / "poses.json")):
            patcher = mock.patch(target, value)
            patcher.start()
            self.addCleanup(patcher.stop)

    def make_teleop(self, cfg, ask_answer="", start="arm1", only=False, status_z=100.0):
        mb.save_config(cfg)
        (Path(self.tmp.name) / "poses.json").write_text(json.dumps({"arm1": POSES, "arm2": POSES}))
        arms = {n: FakeArm(n, status_z) for n in cfg["arms"]}
        tele = arm_teleop.Teleop(copy.deepcopy(cfg), arms, start, FakeTerm(ask_answer), only=only)
        tele.status = tele.arm.status()
        return tele

    def saved_config(self):
        return json.loads((Path(self.tmp.name) / "arms.json").read_text())

    def test_goto_calls_arm_goto_once_with_arm_safe_z(self):
        cfg = {"feed_mm_min": 2000, "safe_z_mm": 150.0, "arms": {"arm1": {"safe_z_mm": 120.0}}}
        tele = self.make_teleop(cfg, ask_answer="rework")
        tele.goto()
        self.assertEqual(tele.arm.calls, [("goto", POSES["rework"]["pose"], 120.0, 2000)])

    def test_goto_without_safe_z_does_not_move(self):
        tele = self.make_teleop(cfg_with_two_arms(), ask_answer="rework")
        tele.goto()
        self.assertEqual(tele.arm.calls, [])

    def test_set_safe_z_writes_arm_entry(self):
        tele = self.make_teleop(cfg_with_two_arms(), status_z=133.3)
        tele.set_safe_z()
        saved = self.saved_config()
        self.assertEqual(saved["arms"]["arm1"]["safe_z_mm"], 133.3)
        self.assertNotEqual(saved.get("safe_z_mm"), 133.3)

    def test_belt_key_uses_own_arm(self):
        tele = self.make_teleop(cfg_with_two_arms(), start="arm2", only=True)
        tele.on_key(",")
        self.assertEqual((tele.arm.name, tele.arm.calls[-1]), ("arm2", ("belt", -10.0)))

    def test_poll_rereads_arm_values(self):
        tele = self.make_teleop(cfg_with_two_arms())
        saved = self.saved_config()
        saved["arms"]["arm1"]["safe_z_mm"] = 111.0
        mb.save_config(saved)
        tele.poll()
        self.assertEqual(mb.arm_setting(tele.cfg, "arm1", "safe_z_mm"), 111.0)

    def test_z_min_per_arm_blocks_jog_down(self):
        cfg = cfg_with_two_arms()
        cfg["arms"]["arm1"]["z_min_mm"] = 99.0
        tele = self.make_teleop(cfg)
        tele.on_key("f")
        self.assertEqual(tele.arm.calls, [])

    def test_wait_for_node(self):
        class Silent:
            def status(self):
                return None
        self.assertFalse(arm_teleop.wait_for_node(Silent(), timeout=0.1))
        self.assertTrue(arm_teleop.wait_for_node(FakeArm("arm1"), timeout=0.1))

    def test_no_belt_arm_setting_left(self):
        self.assertNotIn("belt_arm", mb.DEFAULT_CONFIG)
        shipped = json.loads((mb.ROOT / "config" / "arms.json").read_text())
        self.assertNotIn("belt_arm", shipped)
        for arm in shipped["arms"].values():
            for key in ("safe_z_mm", "z_min_mm", "pick_z_mm"):
                self.assertIn(key, arm)


if __name__ == "__main__":
    unittest.main()
