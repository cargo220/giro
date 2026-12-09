import unittest

import arm_cmd

P = {"x": 150.0, "y": 120.0, "z": 70.0, "a": 0.0, "b": 0.0, "c": 0.0}
IDENTITY_CALIB = {"fit": {"matrix": [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
                          "range": {"x": [100.0, 300.0], "y": [0.0, 200.0]}}}


class PickSpecTest(unittest.TestCase):
    def test_named_pick(self):
        self.assertEqual(arm_cmd.pick_spec("집는자리", {"집는자리": {"pose": P}}, None, None, None, "line1"), {"name": "집는자리"})

    def test_unknown_name_refused(self):
        with self.assertRaises(ValueError) as ctx:
            arm_cmd.pick_spec("없는자리", {"집는자리": {"pose": P}}, None, None, None, "line1")
        self.assertIn("없는자리", str(ctx.exception))

    def test_block_pick_converts_with_calibration_and_pick_z(self):
        spec = arm_cmd.pick_spec("블럭", {}, [("RED", 160, 120)], IDENTITY_CALIB, 55.0, "line1")
        self.assertEqual((round(spec["x"], 1), round(spec["y"], 1), spec["z"], spec["belt"]), (160.0, 120.0, 55.0, "line1"))

    def test_object_is_synonym_and_no_line_means_no_belt(self):
        spec = arm_cmd.pick_spec("물건", {}, [("OBJ", 170, 67)], IDENTITY_CALIB, 55.0, None)
        self.assertNotIn("belt", spec)
        self.assertEqual(round(spec["x"], 1), 170.0)

    def test_block_pick_refusals(self):
        for blocks, calib, z, word in [([], IDENTITY_CALIB, 55.0, "블럭"), ([("RED", 1, 1), ("BLUE", 2, 2)], IDENTITY_CALIB, 55.0, "블럭"),
                                       ([("RED", 1, 1)], None, 55.0, "보정"), ([("RED", 1, 1)], IDENTITY_CALIB, None, "pick_z_mm")]:
            with self.assertRaises(ValueError) as ctx:
                arm_cmd.pick_spec("블럭", {}, blocks, calib, z, "line1")
            self.assertIn(word, str(ctx.exception))


class TagTest(unittest.TestCase):
    def test_set_tag(self):
        poses = {"arm2": {"poly_drop": {"pose": P}}}
        self.assertEqual(arm_cmd.set_tag(poses, "arm2", "poly_drop", "line2")["arm2"]["poly_drop"]["belt"], "line2")
        self.assertNotIn("belt", arm_cmd.set_tag(poses, "arm2", "poly_drop", None)["arm2"]["poly_drop"])
        with self.assertRaises(ValueError):
            arm_cmd.set_tag(poses, "arm2", "없는자리", "line2")

    def test_set_tag_does_not_mutate_input(self):
        poses = {"arm2": {"poly_drop": {"pose": P}}}
        arm_cmd.set_tag(poses, "arm2", "poly_drop", "line2")
        self.assertNotIn("belt", poses["arm2"]["poly_drop"])


class DescribeTest(unittest.TestCase):
    POSES = {"집는자리": {"pose": P}, "rework": {"pose": dict(P, x=170.0, z=60.0), "belt": "line2"}}

    def test_block_without_poses(self):
        cmd = {"op": "pick_place", "pick": {"x": 230.4, "y": 10.2, "z": 55.0}, "place": {"name": "rework"}}
        self.assertEqual(arm_cmd.describe(cmd, "arm1", "RED"),
                         "arm1: 블럭 RED → X 230.4 Y 10.2 Z 55.0 집어서 rework에 놓는다")

    def test_block_shows_belt_part_and_place_pose(self):
        cmd = {"op": "pick_place", "pick": {"x": 230.4, "y": 10.2, "z": 55.0, "belt": "line1", "part": "cyl"},
               "place": {"name": "rework"}}
        text = arm_cmd.describe(cmd, "arm1", "RED", self.POSES)
        for word in ("벨트 line1", "부품 cyl", "X 230.4 Y 10.2 Z 55.0", "rework(X 170.0 Y 120.0 Z 60.0, 벨트 line2)"):
            self.assertIn(word, text)

    def test_named_shows_both_poses(self):
        cmd = {"op": "pick_place", "pick": {"name": "집는자리"}, "place": {"name": "rework"}}
        self.assertEqual(arm_cmd.describe(cmd, "arm1", poses=self.POSES),
                         "arm1: 집는자리(X 150.0 Y 120.0 Z 70.0) 자리에서 집어서 rework(X 170.0 Y 120.0 Z 60.0, 벨트 line2)에 놓는다")

    def test_named_without_poses_falls_back_to_names(self):
        cmd = {"op": "pick_place", "pick": {"name": "집는자리"}, "place": {"name": "rework"}}
        self.assertEqual(arm_cmd.describe(cmd, "arm1"), "arm1: 집는자리 자리에서 집어서 rework에 놓는다")


class StopTest(unittest.TestCase):
    class Arm:
        name = "arm2"

        def __init__(self, interrupt_times):
            self.sent = []
            self.interrupt_times = interrupt_times

        def send(self, cmd):
            self.sent.append(cmd)
            return "id%d" % len(self.sent)

        def wait_done(self, cid, timeout):
            if self.interrupt_times:
                self.interrupt_times -= 1
                raise KeyboardInterrupt
            return {"id": cid, "ok": True, "reason": ""}

    def test_done_passes_through(self):
        arm = self.Arm(0)
        self.assertEqual(arm_cmd.wait_done_or_stop(arm, "a", 1.0, lambda s: None)["ok"], True)
        self.assertEqual(arm.sent, [])

    def test_ctrl_c_sends_stop(self):
        arm, said = self.Arm(1), []
        self.assertIs(arm_cmd.wait_done_or_stop(arm, "a", 1.0, said.append), arm_cmd.STOP_SENT)
        self.assertEqual(arm.sent, [{"op": "stop"}])
        self.assertIn("stop", said[-1])

    def test_second_ctrl_c_while_waiting_for_stop_ack(self):
        arm, said = self.Arm(2), []
        self.assertIs(arm_cmd.wait_done_or_stop(arm, "a", 1.0, said.append), arm_cmd.STOP_SENT)
        self.assertEqual(arm.sent, [{"op": "stop"}])             # stop은 한 번만 보낸다


class RecheckTest(unittest.TestCase):
    def test_same_block_passes(self):
        self.assertIsNone(arm_cmd.recheck_block(("RED", 161, 122), ("RED", 160, 120)))

    def test_moved_or_unstable_or_other_block_refused(self):
        for got, word in ((("RED", 164, 120), "움직였다"), ("블럭이 2개 보인다", "2개"), (("BLUE", 160, 120), "BLUE")):
            why = arm_cmd.recheck_block(got, ("RED", 160, 120))
            self.assertIsNotNone(why, got)
            self.assertIn(word, why)
            self.assertIn("보내지 않는다", why)


class PickZTest(unittest.TestCase):
    def test_resolve(self):
        self.assertIsNone(arm_cmd.resolve_pick_z(None, ""))
        self.assertEqual(arm_cmd.resolve_pick_z(55.0, "cyl"), 55.0)
        z = {"": 55.0, "cyl": 48.0}
        self.assertEqual(arm_cmd.resolve_pick_z(z, ""), 55.0)
        self.assertEqual(arm_cmd.resolve_pick_z(z, "cyl"), 48.0)
        self.assertIsNone(arm_cmd.resolve_pick_z(z, "poly"))     # 부품 높이를 추측하지 않는다

    def test_update(self):
        self.assertEqual(arm_cmd.update_pick_z(None, "", 50.0), 50.0)
        self.assertEqual(arm_cmd.update_pick_z(55.0, "", 50.0), 50.0)
        self.assertEqual(arm_cmd.update_pick_z(55.0, "cyl", 48.0), {"": 55.0, "cyl": 48.0})
        self.assertEqual(arm_cmd.update_pick_z(None, "cyl", 48.0), {"cyl": 48.0})
        self.assertEqual(arm_cmd.update_pick_z({"": 55.0, "cyl": 48.0}, "", 50.0), {"": 50.0, "cyl": 48.0})

    def test_update_does_not_mutate_input(self):
        z = {"": 55.0}
        arm_cmd.update_pick_z(z, "cyl", 48.0)
        self.assertEqual(z, {"": 55.0})


if __name__ == "__main__":
    unittest.main()
