import unittest
from unittest import mock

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



class CameraRefTest(unittest.TestCase):
    """저장한 자리로 집을 때 카메라 기준 픽셀로 부품 자리를 확인한다."""
    REF = {"line": "line1", "u": 199, "v": 165, "tol_px": 6.0}

    def test_ref_offset_warns_instead_of_refusing(self):
        line = {"axis": "y", "px_per_mm": -1.28}
        ref = {"line": "line1", "u": 197, "v": 192, "tol_px": 6.0}
        # 2026-12-10 현장: (200, 182)는 (+3, -10) px 벗어나 막혔다. 이제 알리고 옮겨 잡는다
        off, msgs = arm_cmd.plan_ref_offset(ref, ("BLUE", 200, 182), line, [-1.0, 0.0], True, max_mm=10.0)
        self.assertIsNotNone(off)
        self.assertTrue(msgs[0].startswith("주의:"))
        self.assertIn("옮겨 잡기:", msgs[-1])
        off, msgs = arm_cmd.plan_ref_offset(ref, ("BLUE", 198, 193), line, [-1.0, 0.0], True, max_mm=10.0)
        self.assertTrue(msgs[0].startswith("카메라 확인"))
        off, msgs = arm_cmd.plan_ref_offset(ref, ("BLUE", 197, 160), line, [-1.0, 0.0], True, max_mm=10.0)
        self.assertIsNone(off)                                           # 25 mm: 한도 밖이면 저장한 자세 그대로
        self.assertIn("한도", msgs[-1])
        off, msgs = arm_cmd.plan_ref_offset(ref, "블럭이 2개 보인다", line, [-1.0, 0.0], True, max_mm=10.0)
        self.assertEqual((off, len(msgs)), (None, 1))                    # 못 봐도 막지 않는다
        off, msgs = arm_cmd.plan_ref_offset(ref, ("BLUE", 200, 182), line, None, True, max_mm=10.0)
        self.assertIsNone(off)

    def test_check_ref(self):
        self.assertIsNone(arm_cmd.check_ref(self.REF, ("OBJ", 203, 163)))
        why = arm_cmd.check_ref(self.REF, ("OBJ", 207, 165))          # 옆으로 8 px
        self.assertIn("(+8, +0) px", why)
        self.assertIn("벨트 가운데", why)
        self.assertIsNotNone(arm_cmd.check_ref(self.REF, ("OBJ", 199, 158)))   # 앞뒤로 7 px
        self.assertIn("보지 못했다", arm_cmd.check_ref(self.REF, "블럭이 2개 보인다"))
        self.assertIsNone(arm_cmd.check_ref({"line": "line1", "u": 199, "v": 165}, ("OBJ", 204, 165)))  # 기본 6 px

    def test_set_ref(self):
        poses = {"arm2": {"pick_cyl": {"pose": {"x": 1, "y": 2, "z": 3, "a": 0, "b": 0, "c": 0}}}}
        out = arm_cmd.set_ref(poses, "arm2", "pick_cyl", self.REF)
        self.assertEqual(out["arm2"]["pick_cyl"]["camera_ref"], self.REF)
        self.assertNotIn("camera_ref", poses["arm2"]["pick_cyl"])        # 원본은 그대로
        self.assertNotIn("camera_ref", arm_cmd.set_ref(out, "arm2", "pick_cyl", None)["arm2"]["pick_cyl"])
        with self.assertRaises(ValueError):
            arm_cmd.set_ref(poses, "arm2", "없는자리", self.REF)

    def test_describe_shows_ref(self):
        poses = {"pick_cyl": {"pose": {"x": 60.0, "y": -195.0, "z": 76.6, "a": 0, "b": 0, "c": 0}, "camera_ref": self.REF},
                 "roller": {"pose": {"x": -10.3, "y": -275.4, "z": 86.2, "a": 0, "b": 0, "c": 0}}}
        text = arm_cmd.describe({"pick": {"name": "pick_cyl"}, "place": {"name": "roller"}}, "arm2", "", poses)
        self.assertIn("카메라 기준 (199, 165)±6 px", text)


class RefOffsetTest(unittest.TestCase):
    """카메라로 본 부품이 기준 자리에서 비킨 픽셀을 저장한 자리를 옮길 팔 mm로 바꾼다."""
    REF = {"line": "line1", "u": 199, "v": 165, "tol_px": 6.0}
    LINE = {"axis": "y", "px_per_mm": -1.28}      # 2026-12-10 line1: 벨트 D+에 화면 v가 1.28 px씩 준다
    BELT = [-1.0, 0.0]                             # 벨트 D+가 팔 −X 쪽

    def test_side_offset_goes_to_arm_y(self):
        # 화면 오른쪽(+u)으로 6 px: 위에서 내려다본 카메라라 팔 +Y로 4.69 mm
        dx, dy, along, side = arm_cmd.ref_offset(self.REF, ("OBJ", 205, 165), self.LINE, self.BELT)
        self.assertAlmostEqual(dx, 0.0)
        self.assertAlmostEqual(dy, 6 / 1.28)
        self.assertAlmostEqual(side, 6 / 1.28)
        # 카메라가 뒤집혀 있지 않다고 하면 반대
        dx, dy, _, _ = arm_cmd.ref_offset(self.REF, ("OBJ", 205, 165), self.LINE, self.BELT, mirror=False)
        self.assertAlmostEqual(dy, -6 / 1.28)

    def test_belt_offset_goes_along_belt(self):
        # 화면 아래(+v)로 2 px = 벨트 D− 쪽으로 1.56 mm = 팔 +X
        dx, dy, along, side = arm_cmd.ref_offset(self.REF, ("OBJ", 199, 167), self.LINE, self.BELT)
        self.assertAlmostEqual(along, -2 / 1.28)
        self.assertAlmostEqual(dx, 2 / 1.28)
        self.assertAlmostEqual(dy, 0.0)
        self.assertEqual(arm_cmd.ref_offset(self.REF, ("OBJ", 199, 165), self.LINE, self.BELT)[:2], (0.0, 0.0))

    def test_describe_offset(self):
        poses = {"pick_cyl": {"pose": {"x": 60.0, "y": -195.0, "z": 76.6, "a": 0, "b": 0, "c": 0}},
                 "roller": {"pose": {"x": -10.3, "y": -275.4, "z": 86.2, "a": 0, "b": 0, "c": 0}}}
        cmd = {"pick": {"name": "pick_cyl", "offset": {"x": 1.56, "y": -2.3}}, "place": {"name": "roller"}}
        self.assertIn("X +1.6 Y -2.3 mm 옮겨", arm_cmd.describe(cmd, "arm2", "", poses))

    def test_line_params_reads_line1(self):
        cfg = arm_cmd.line_params("line1")
        self.assertEqual(cfg["axis"], "y")
        self.assertLess(cfg["px_per_mm"], 0)


class SortCommandTest(unittest.TestCase):
    """sort: 보이는 부품의 종류를 골라 그 종류의 pick·place로 pick 명령에 넘긴다."""
    SHAPE = {"w": 110.0, "h": 47.0, "px": 3600.0, "M": 112.0, "m": 46.0, "sol": 0.80, "den": 0.70, "per": 380.0}
    TABLE = {"parts": {"3_under_L": {"color": "BLUE", "pick": "pick_3_under_L", "place": "poly_drop",
                                     "shape": {k: [v, 0.0] for k, v in SHAPE.items()}},
                       "6_fender": {"color": "RED", "pick": "pick_6_fender", "place": "poly_drop",
                                    "shape": {"w": [112.0, 0.0], "h": [50.0, 0.0], "px": [4600.0, 0.0], "sol": [0.95, 0.0]}}}}
    POSES = {"arm2": {"pick_3_under_L": {"pose": {}}, "poly_drop": {"pose": {}, "belt": "line2"}}}

    def run_sort(self, got, poses=None):
        import argparse
        args = argparse.Namespace(arm="arm2", part="", words=["sort"])
        seen = {}

        def fake_pick(a, cfg):
            seen["words"] = list(a.words)
            return 0
        with mock.patch.object(arm_cmd, "read_shapes", return_value=(got, 0)), \
                mock.patch("parts_table.load", return_value=self.TABLE), \
                mock.patch("arm_teleop.load_poses", return_value=poses or self.POSES), \
                mock.patch.object(arm_cmd, "cmd_pick_place", side_effect=fake_pick), \
                mock.patch("builtins.print"):
            rc = arm_cmd.cmd_sort(args, {})
        return rc, seen.get("words")

    def test_sort_picks_classified_kind(self):
        got = [("BLUE", 198, 193, dict(self.SHAPE)) for _ in range(10)]
        self.assertEqual(self.run_sort(got), (0, ["pick", "pick_3_under_L", "place", "poly_drop"]))

    def test_sort_refuses_unknown_or_missing_pose(self):
        far = [("BLUE", 198, 193, {"w": 60.0, "h": 60.0, "px": 2000.0, "sol": 0.5}) for _ in range(10)]
        self.assertEqual(self.run_sort(far), (1, None))
        few = [("BLUE", 198, 193, dict(self.SHAPE)) for _ in range(3)]
        self.assertEqual(self.run_sort(few), (1, None))
        got = [("BLUE", 198, 193, dict(self.SHAPE)) for _ in range(10)]
        self.assertEqual(self.run_sort(got, poses={"arm2": {"poly_drop": {"pose": {}}}}), (1, None))   # pick 자세 없음

    def test_shape_reader_keeps_single_object_lines(self):
        from collections import deque
        r = arm_cmd.ShapeReader.__new__(arm_cmd.ShapeReader)
        r.q = deque(["BLUE@198,193;px=3600;sol=0.8", "", "BLUE@198,193;px=3610 RED@10,10;px=200",
                     "BLUE@199,193;px=3590;sol=0.81"])
        got, many = r.collect(5, timeout=0.1)
        self.assertEqual([(g[0], g[1], g[3]["px"]) for g in got], [("BLUE", 198, 3600.0), ("BLUE", 199, 3590.0)])
        self.assertEqual(many, 1)

    def run_learn(self, got):
        import argparse
        args = argparse.Namespace(arm="arm2", part="", words=["learn", "3_under_L"])
        cfg = {"arms": {"arm2": {"controller": "ctrl2"}}}
        with mock.patch.object(arm_cmd, "read_shapes", return_value=(got, 0)), \
                mock.patch("devices.line_for_controller", return_value=("line1", {})), \
                mock.patch.object(arm_cmd, "line_params", return_value={"axis": "y", "center_y": 193.0}), \
                mock.patch("parts_table.load", return_value={"parts": {}}), \
                mock.patch("parts_table.save") as save, \
                mock.patch("builtins.print"):
            rc = arm_cmd.cmd_learn(args, cfg)
        return rc, save.called

    def test_learn_only_at_stop_line(self):
        at = [("BLUE", 198, 193 + (i % 3) - 1, dict(self.SHAPE)) for i in range(15)]
        self.assertEqual(self.run_learn(at), (0, True))
        off = [("BLUE", 198, 172, dict(self.SHAPE)) for _ in range(15)]     # 손으로 놓아 정렬 자리 위
        self.assertEqual(self.run_learn(off), (1, False))

    def test_stop_gap(self):
        got = [("RED", 120, v, {}) for v in (190, 191, 199)]
        self.assertEqual(arm_cmd.stop_gap(got, {"axis": "y", "center_y": 193.0}), (-2.0, 193.0))
        self.assertEqual(arm_cmd.stop_gap(got, {"axis": "x", "center_x": 100.0}), (20.0, 100.0))
        self.assertEqual(arm_cmd.stop_gap(got, {"axis": "y"}), (None, None))

    def test_camera_silent_reason(self):
        class FakeRb:
            def __init__(self, lines):
                self.lines = lines

            def poll(self):
                pass

            def stable(self):
                return "블럭이 안 보인다"
        self.assertEqual(arm_cmd.wait_stable(FakeRb(0), wait=0.0), arm_cmd.CAMERA_SILENT)
        self.assertEqual(arm_cmd.wait_stable(FakeRb(5), wait=0.0), "블럭이 안 보인다")
        from collections import deque
        r = arm_cmd.ShapeReader.__new__(arm_cmd.ShapeReader)
        r.q, r.lines = deque(["", ""]), 0                 # 물건이 없어도 줄은 온다
        r.collect(5, timeout=0.05)
        self.assertEqual(r.lines, 2)

    def test_majority(self):
        self.assertEqual(arm_cmd.majority(["BLUE", "BLUE", "OBJ"]), "BLUE")
        self.assertIsNone(arm_cmd.majority([]))



class PartItemTest(unittest.TestCase):
    def test_records_seen_color(self):
        # 형태로 고른 종류의 가르친 색이 아니라 카메라가 본 색을 순서 기록에 적는다(arm1이 색으로 바구니를 고른다)
        entry = {"color": "RED", "look": "빨강 H 모양", "pick": "pick_4_tank"}
        self.assertEqual(arm_cmd.part_item("4_tank", entry, "GREEN")["color"], "GREEN")
        self.assertEqual(arm_cmd.part_item("4_tank", entry, "OBJ")["color"], "RED")
        self.assertEqual(arm_cmd.part_item("4_tank", entry)["color"], "RED")
        self.assertEqual(arm_cmd.part_item("4_tank", dict(entry, seen="BLUE"))["color"], "BLUE")   # sort loop는 entry에 싣는다


class LineAutoTest(unittest.TestCase):
    """sort loop가 라인 자동을 스스로 켠다(2026-12-15 Lee: y를 누르고도 라인이 manual이라 멈춘 것처럼 보였다)."""

    def make(self, start="manual", refuse=False):
        t = {"now": 0.0}
        st = {"state": start}
        sent = []

        def publish(on):
            sent.append(on)
            if not refuse:
                st["state"] = ("feed" if on else "manual")

        def sleep(sec):
            t["now"] += sec
        return st, sent, publish, (lambda: st["state"]), (lambda: t["now"]), sleep

    def test_turns_on_and_waits_for_state(self):
        st, sent, publish, read, clock, sleep = self.make()
        self.assertTrue(arm_cmd.set_line_auto(publish, read, True, clock=clock, sleep=sleep))
        self.assertEqual((sent[-1], st["state"]), (True, "feed"))
        self.assertTrue(arm_cmd.set_line_auto(publish, read, False, clock=clock, sleep=sleep))
        self.assertEqual(st["state"], "manual")

    def test_already_on_sends_nothing(self):
        st, sent, publish, read, clock, sleep = self.make(start="hold")
        self.assertTrue(arm_cmd.set_line_auto(publish, read, True, clock=clock, sleep=sleep))
        self.assertEqual(sent, [])

    def test_line_refuses(self):
        # 카메라 줄이 안 오면 라인이 자동을 켜지 않는다. 다시 보내다 기다림이 끝나면 False
        st, sent, publish, read, clock, sleep = self.make(refuse=True)
        self.assertFalse(arm_cmd.set_line_auto(publish, read, True, wait=3.0, clock=clock, sleep=sleep))
        self.assertGreater(len(sent), 1)
        self.assertLessEqual(clock(), 3.5)

    def test_manual_with_suffix(self):
        st, sent, publish, read, clock, sleep = self.make(start="manual 검사 0/123 mm", refuse=True)
        self.assertFalse(arm_cmd.set_line_auto(publish, read, True, wait=1.0, clock=clock, sleep=sleep))
        self.assertTrue(arm_cmd.set_line_auto(publish, read, False, clock=clock, sleep=sleep))

    def test_no_state_yet(self):
        st, sent, publish, read, clock, sleep = self.make(start=None, refuse=True)
        self.assertFalse(arm_cmd.set_line_auto(publish, read, True, wait=1.0, clock=clock, sleep=sleep))


class PanelLoopTest(unittest.TestCase):
    """line2(arm1): 앞뒤 촬영을 마친 패널이 서면 순서 기록 맨 앞의 종류로 집는 자세를 골라 바구니에 놓는다(2026-12-16 Lee)."""
    POSES = {"pick_4_tank": {}, "pick_boomerang": {}, "pick_u_shape": {}, "basket_poly": {}, "basket_ng": {}}

    def test_panel_pick(self):
        pick = arm_cmd.panel_pick
        self.assertEqual(pick({"kind": "boomerang_green", "pick": "pick_4_tank"}, self.POSES), "pick_boomerang")
        self.assertEqual(pick({"kind": "4_tank", "pick": "pick_4_tank"}, self.POSES), "pick_4_tank")
        self.assertEqual(pick({"kind": "u_shape", "pick": "pick_u_shape"}, self.POSES), "pick_u_shape")
        self.assertEqual(pick({"kind": "rear_blue", "pick": "pick_4_tank"}, self.POSES), "pick_4_tank")   # pick_rear가 없으면 arm2 자세 이름
        self.assertIsNone(pick({"kind": "x_part", "pick": "pick_x"}, self.POSES))
        self.assertIsNone(pick(None, self.POSES))

    def make(self, states, queue, poses=None, fail=False, arm="Idle", judge=None):
        log = {"jobs": [], "said": [], "popped": 0}
        st = list(states)
        q = list(queue)

        def read_state():
            return st.pop(0) if len(st) > 1 else st[0]

        def run_job(pick, place, item, dz=0.0):
            log["jobs"].append((pick, place, item.get("kind")))
            log.setdefault("dz", []).append(dz)
            return 1 if fail else 0

        def pop():
            log["popped"] += 1
            return q.pop(0) if q else None
        def set_auto(on):
            log.setdefault("auto", []).append(on)
            return True
        loop = arm_cmd.PanelLoop(read_state, lambda: q[0] if q else None, pop, run_job,
                                 lambda: self.POSES if poses is None else poses, lambda: arm,
                                 say=log["said"].append, sleep=lambda s: None, clock=iter(range(10 ** 6)).__next__,
                                 set_auto=set_auto, judge=judge)
        return loop, log, q

    def test_judge_picks_basket(self):
        # 2026-12-16 Lee: 앞뒤 촬영 뒤 판정해 불량은 basket_ng, 정상은 basket_poly. 모름도 사람이 다시 보게 basket_ng
        results = [{"verdict": "ng", "shape": "H", "score": 0.6, "thr": 0.5, "compared": 3},
                   {"verdict": "ok", "shape": "H", "score": 0.3, "thr": 0.5, "compared": 60},
                   {"verdict": "unknown", "why": "견준 사진이 4장뿐"},
                   {"verdict": "none", "shape": "U", "why": "기준값 없음"},
                   None]                                                # 사진 도구가 없다
        items = [{"kind": "4_tank", "pick": "pick_4_tank"} for _ in results]
        seen = []

        def judge(item):
            seen.append(item["kind"])
            return results[len(seen) - 1]
        loop, log, _ = self.make(["hold 1", "feed"] * 5, items, judge=judge)
        for _ in results:
            self.assertTrue(loop.step())
        self.assertEqual([j[1] for j in log["jobs"]], ["basket_ng", "basket_poly", "basket_ng", "basket_poly", "basket_poly"])
        self.assertEqual(log["dz"], [0.0, 0.0, 20.0, 20.0, 40.0])        # 바구니마다 따로 쌓는다
        self.assertEqual(loop.counts["ng"], 1)
        self.assertEqual(loop.counts["unknown"], 1)
        self.assertTrue(any("사진 도구" in m for m in log["said"]))
        self.assertIn("불량 1", arm_cmd.panel_summary(loop))

    def test_ng_without_ng_basket_waits(self):
        poses = {"pick_4_tank": {}, "basket_poly": {}}
        loop, log, _ = self.make(["hold 1"], [{"kind": "4_tank", "pick": "pick_4_tank"}], poses=poses,
                                 judge=lambda item: {"verdict": "ng", "shape": "H"})
        self.assertTrue(loop.step())
        self.assertEqual(log["jobs"], [])                               # 불량을 정상 바구니에 넣지 않는다
        self.assertEqual(log["popped"], 0)
        self.assertTrue(any("basket_ng" in m for m in log["said"]))

    def test_picks_front_item_into_basket(self):
        loop, log, _ = self.make(["hold 1", "hold 1", "feed", "feed"], [{"kind": "boomerang_blue", "pick": "pick_4_tank"}])
        self.assertTrue(loop.step())
        self.assertEqual(log["jobs"], [("pick_boomerang", "basket_poly", "boomerang_blue")])
        self.assertEqual(log["popped"], 1)                              # 옮긴 부품은 순서 기록에서 꺼낸다
        self.assertTrue(loop.step())
        self.assertEqual(len(log["jobs"]), 1)                           # 서 있는 부품이 없으면 기다린다

    def test_basket_height_steps_up(self):
        # 놓을 때마다 20 mm씩 높여 다섯 번(0~80 mm) 뒤에는 처음 높이로, 그때 바구니를 비우라고 알린다
        items = [{"kind": "4_tank", "pick": "pick_4_tank"} for _ in range(6)]
        loop, log, _ = self.make(["hold 1", "feed"] * 6, items)
        for _ in range(6):
            self.assertTrue(loop.step())
        self.assertEqual(log["dz"], [0.0, 20.0, 40.0, 60.0, 80.0, 0.0])
        self.assertEqual(sum("비운다" in m for m in log["said"]), 1)

    def test_belt2_runs_only_when_panel_comes(self):
        # 2026-12-16 Lee: 벨트 2는 평소 서 있다가, arm2가 패널을 넘기면(순서 기록이 생기면) 돌고, 다 집어 가면 선다
        loop, log, q = self.make(["manual"], [])
        self.assertTrue(loop.step())
        self.assertEqual(log.get("auto"), None)                         # 넘어온 패널이 없으면 켜지 않는다
        q.append({"kind": "4_tank", "pick": "pick_4_tank"})
        self.assertTrue(loop.step())
        self.assertEqual(log["auto"], [True])                           # 패널이 넘어오면 켠다
        loop2, log2, _ = self.make(["hold 1", "hold 1", "feed", "feed", "manual", "manual"], [{"kind": "4_tank", "pick": "pick_4_tank"}])
        self.assertTrue(loop2.step())                                   # 집어 바구니로, 순서 기록이 빈다
        self.assertTrue(loop2.step())
        self.assertEqual(log2["auto"], [False])                         # 남은 패널이 없어 세운다
        self.assertTrue(loop2.step())
        self.assertEqual(log2["auto"], [False])                         # 이미 섰으면 더 보내지 않는다

    def test_unknown_held_panel_keeps_belt(self):
        # 순서 기록은 비었는데 패널이 서 있으면(손으로 올림) 세우지 않고 알린다
        loop, log, _ = self.make(["hold 1"], [])
        self.assertTrue(loop.step())
        self.assertEqual(log.get("auto"), None)

    def test_unknown_panel_waits(self):
        loop, log, _ = self.make(["hold 1"], [])
        self.assertTrue(loop.step()); self.assertTrue(loop.step())
        self.assertEqual(log["jobs"], [])
        self.assertEqual(sum("순서 기록" in m for m in log["said"]), 1)    # 같은 hold에는 한 번만 알린다
        loop2, log2, _ = self.make(["hold 1"], [{"kind": "x_part", "pick": "pick_x"}])
        self.assertTrue(loop2.step())
        self.assertEqual(log2["jobs"], [])
        self.assertEqual(log2["popped"], 0)
        loop3, log3, _ = self.make(["hold 1"], [{"kind": "4_tank", "pick": "pick_4_tank"}], poses={"pick_4_tank": {}})
        self.assertTrue(loop3.step())
        self.assertEqual(log3["jobs"], [])                              # 바구니 자리가 없다
        self.assertTrue(any("basket_poly" in m for m in log3["said"]))

    def test_failed_job_stops_and_keeps_queue(self):
        loop, log, _ = self.make(["hold 1"], [{"kind": "4_tank", "pick": "pick_4_tank"}], fail=True)
        self.assertFalse(loop.step())
        self.assertEqual(log["popped"], 0)

    def test_arm_stop_states(self):
        loop, log, _ = self.make(["hold 1"], [{"kind": "4_tank"}], arm="Alarm")
        self.assertFalse(loop.step())
        loop2, log2, _ = self.make(["hold 1"], [{"kind": "4_tank"}], arm="Run")
        self.assertTrue(loop2.step())
        self.assertEqual(log2["jobs"], [])


class SortLoopTest(unittest.TestCase):
    """sort loop: 처음 한 번만 확인받고, 부품이 설 때마다 구별해서 옮긴다. 원기둥은 롤러 검사와 맞물린다."""
    POSES = {"pick_4_tank": {}, "poly_drop": {"belt": "line2"}, "pick_cyl": {}, "roller": {}, "park": {}}
    TANK = {"color": "RED", "look": "빨강 H 모양", "pick": "pick_4_tank", "place": "poly_drop"}
    CYL = {"color": "BLUE", "look": "파랑 원기둥", "pick": "pick_cyl", "place": "roller"}

    def test_hold_count(self):
        self.assertEqual(arm_cmd.hold_count("hold 1"), 1)
        self.assertEqual(arm_cmd.hold_count("hold 0 검사 40/123 mm"), 0)
        self.assertIsNone(arm_cmd.hold_count("hold 1 (팔 작업 대기)"))
        self.assertIsNone(arm_cmd.hold_count("feed 검사 40/123 mm"))
        self.assertIsNone(arm_cmd.hold_count(None))

    def test_sort_action(self):
        busy = {"active": True, "done": False, "range_mm": 40.0, "need_mm": 123.1}
        done = {"active": True, "done": True, "range_mm": 124.0, "need_mm": 123.1}
        act = arm_cmd.sort_action
        self.assertEqual(act("4_tank", self.TANK, True, busy, self.POSES)[:3], ("pick", "pick_4_tank", "poly_drop"))
        self.assertEqual(act("cyl", self.CYL, False, None, self.POSES)[:3], ("roller", "pick_cyl", "roller"))
        self.assertEqual(act("cyl", self.CYL, True, busy, self.POSES)[0], "reverse")       # 롤러 검사가 남음
        self.assertEqual(act("cyl", self.CYL, True, done, self.POSES)[0], "wait")          # 바구니 자리가 없음
        with_basket = dict(self.POSES, basket_cyl={})
        self.assertEqual(act("cyl", self.CYL, True, done, with_basket)[:3], ("empty", "roller", "basket_cyl"))
        self.assertEqual(act("4_tank", self.TANK, False, None, {"poly_drop": {}})[0], "wait")   # 집는 자세 없음
        self.assertEqual(act("cyl", self.CYL, True, None, with_basket)[0], "wait")      # 검사 상태를 모르면 옮기지 않는다
        self.assertEqual(act("cyl", self.CYL, True, {"active": False}, with_basket)[0], "wait")
        self.assertIsNone(arm_cmd.idle_action(True, busy, with_basket))
        self.assertEqual(arm_cmd.idle_action(True, done, with_basket)[2], "basket_cyl")
        self.assertIsNone(arm_cmd.idle_action(True, done, self.POSES))

    def make(self, states, kinds, occupied=False, insp=None, poses=None, results=None, judge=None, photos=None):
        """states: line/state 글을 차례로 낸다(끝나면 마지막 값). kinds: 구별 결과를 차례로 낸다.
        insp·photos는 사전을 넘기면 시험 도중 바꿀 수 있다. judge는 판정 결과 사전을 차례로 낸다."""
        log = {"jobs": [], "moves": [], "reverse": 0, "said": [], "reinspect": 0, "judged": []}
        st = list(states)
        ks = list(kinds)
        res = list(results or [])
        roller = {"occ": occupied}

        def read_state():
            return st.pop(0) if len(st) > 1 else st[0]

        def classify(_got):
            kind = ks.pop(0) if ks else None
            entry = {"4_tank": self.TANK, "cyl": self.CYL}.get(kind)
            return kind, entry, "" if kind else "어느 종류와도 멀다"

        def run_job(pick, place, item):
            log["jobs"].append((pick, place, item.get("kind")))
            if place == "roller":
                roller["occ"] = True
            if pick == "roller":
                roller["occ"] = False
            return res.pop(0) if res else 0

        def move(name):
            log["moves"].append(name)
            return 0

        def reverse():
            log["reverse"] += 1

        verdicts = list(judge) if judge is not None else None
        log["photos"] = {"p": photos}                                     # 시험 도중 사진 도구 상태를 바꾼다

        def judge_fn(folder, type_):
            log["judged"].append(folder)
            return verdicts.pop(0) if verdicts else None

        def reinspect():
            log["reinspect"] += 1

        loop = arm_cmd.SortLoop(read_state, lambda: insp, lambda: [], classify, run_job, move, reverse,
                                lambda: poses or self.POSES, lambda: roller["occ"], lambda: "Idle",
                                say=log["said"].append, sleep=lambda s: None, clock=iter(range(10**6)).__next__,
                                judge=judge_fn if verdicts is not None else None,
                                read_photos=lambda: log["photos"]["p"],
                                publish_reinspect=reinspect)
        return loop, log

    DONE = {"active": True, "done": True, "run": 3, "range_mm": 124.0, "need_mm": 123.1}
    PHOTOS = {"run": 3, "dir": "dataset/inspect/x", "frames": 40, "max_gap_deg": 7.0, "complete": True}
    BASKETS = dict(POSES, basket_cyl={}, basket_ng={})

    def test_verdict_sends_to_basket(self):
        for result, dest in (("ok", "basket_cyl"), ("ng", "basket_ng")):
            loop, log = self.make(["feed"], [], occupied=True, insp=dict(self.DONE), poses=self.BASKETS,
                                  judge=[{"result": result, "score": 1.0}], photos=dict(self.PHOTOS))
            self.assertTrue(loop.step())
            self.assertEqual(log["judged"], ["dataset/inspect/x"])
            self.assertEqual(log["jobs"], [("roller", dest, "cylinder")])

    def test_unknown_looks_again_then_ng(self):
        insp, photos = dict(self.DONE), dict(self.PHOTOS)
        loop, log = self.make(["feed"], [], occupied=True, insp=insp, poses=self.BASKETS, photos=photos,
                              judge=[{"result": "unknown", "relook": True, "why": "빈 곳"},
                                     {"result": "unknown", "relook": True}])
        self.assertTrue(loop.step())
        self.assertEqual((log["reinspect"], log["jobs"]), (1, []))      # 한 바퀴 더 본다
        self.assertTrue(loop.step())
        self.assertEqual(len(log["judged"]), 1)                          # 같은 검사를 다시 판정하지 않는다
        insp.update(run=4, done=False)                                   # 라인이 다시 본다
        self.assertTrue(loop.step())
        self.assertEqual(log["jobs"], [])
        insp.update(done=True)
        photos.update(run=4, dir="dataset/inspect/y")
        self.assertTrue(loop.step())                                     # 다시 봐도 모름: 불량 자리(사람이 본다)
        self.assertEqual(log["judged"], ["dataset/inspect/x", "dataset/inspect/y"])
        self.assertEqual(log["jobs"], [("roller", "basket_ng", "cylinder")])
        self.assertEqual(log["reinspect"], 1)

    def test_no_recorder_goes_to_basket(self):
        loop, log = self.make(["feed"], [], occupied=True, insp=dict(self.DONE), poses=self.BASKETS,
                              judge=[], photos=None)                  # 사진 도구가 없다(inspect:=true 아님)
        self.assertTrue(loop.step())
        self.assertEqual(log["jobs"], [("roller", "basket_cyl", "cylinder")])
        self.assertTrue(any("판정 없이" in m for m in log["said"]))

    def test_missing_photos_or_failed_judge_looks_again(self):
        # 사진 도구는 있는데 이 검사의 사진이 없거나 판정이 실패하면, 정상 바구니가 아니라 한 바퀴 더 → 불량 자리
        for photos, verdicts in ((dict(self.PHOTOS, run=2), []), (dict(self.PHOTOS), [None, None])):
            insp = dict(self.DONE)
            loop, log = self.make(["feed"], [], occupied=True, insp=insp, poses=self.BASKETS, judge=verdicts,
                                  photos=photos)
            self.assertTrue(loop.step())
            self.assertEqual((log["reinspect"], log["jobs"]), (1, []))
            insp.update(run=4)
            self.assertTrue(loop.step())
            self.assertEqual(log["jobs"], [("roller", "basket_ng", "cylinder")])

    def test_recorder_lost_while_looking_again(self):
        insp = dict(self.DONE)
        loop, log = self.make(["feed"], [], occupied=True, insp=insp, poses=self.BASKETS, photos=dict(self.PHOTOS),
                              judge=[{"result": "unknown", "relook": True, "why": "빈 곳"}])
        self.assertTrue(loop.step())
        self.assertEqual(log["reinspect"], 1)
        log["photos"]["p"] = None                                        # 다시 보는 중에 사진 도구가 끊겼다
        insp.update(run=4)
        self.assertTrue(loop.step())
        self.assertEqual(log["jobs"], [("roller", "basket_ng", "cylinder")])  # 정상 바구니로 보내지 않는다
        self.assertTrue(any("사진 도구가 끊겨" in m for m in log["said"]))

    def test_unknown_that_looking_again_cannot_fix(self):
        loop, log = self.make(["feed"], [], occupied=True, insp=dict(self.DONE), poses=self.BASKETS,
                              judge=[{"result": "unknown", "relook": False, "why": "화면 상태 bad"}],
                              photos=dict(self.PHOTOS))
        self.assertTrue(loop.step())
        self.assertEqual(log["reinspect"], 0)                            # 다시 돌려도 같다
        self.assertEqual(log["jobs"], [("roller", "basket_ng", "cylinder")])
        self.assertTrue(any("다시 학습" in m for m in log["said"]))

    def test_ng_without_spot_waits(self):
        poses = dict(self.POSES, basket_cyl={})
        loop, log = self.make(["hold 1", "hold 1 검사 끝"], ["cyl", "cyl", "cyl"], occupied=True, insp=dict(self.DONE),
                              poses=poses, judge=[{"result": "ng"}], photos=dict(self.PHOTOS))
        self.assertTrue(loop.step())
        self.assertTrue(loop.step())
        self.assertEqual(log["jobs"], [])                                # 불량을 정상 바구니로 보내지 않는다
        self.assertEqual(len([m for m in log["said"] if "basket_ng" in m and "저장돼 있지 않다" in m]), 1)
        poses["basket_ng"] = {}                                          # 가르치면 옮긴다
        loop.skip_hold = None
        self.assertTrue(loop.step())
        self.assertEqual(log["jobs"], [("roller", "basket_ng", "cylinder")])

    def test_panel_then_cylinder(self):
        loop, log = self.make(["hold 1", "feed", "hold 1", "feed"], ["4_tank", "cyl"])
        self.assertTrue(loop.step())                    # 패널: 벨트 2로
        self.assertEqual(log["jobs"][-1], ("pick_4_tank", "poly_drop", "4_tank"))
        self.assertTrue(loop.step())                    # 원기둥: 롤러로 올리고 팔을 park로 치운다
        self.assertEqual(log["jobs"][-1], ("pick_cyl", "roller", "cyl"))
        self.assertEqual(log["moves"], ["park"])
        self.assertEqual(loop.done_jobs, 2)

    def test_full_roller_reverses(self):
        insp = {"active": True, "done": False, "range_mm": 40.0, "need_mm": 123.1}
        loop, log = self.make(["hold 1", "reverse"], ["cyl"], occupied=True, insp=insp)
        self.assertTrue(loop.step())
        self.assertEqual(log["reverse"], 1)             # 라인이 뒤로 돌려 검사를 마친다
        self.assertEqual(log["jobs"], [])

    def test_done_inspection_empties_roller_first(self):
        insp = {"active": True, "done": True, "range_mm": 124.0, "need_mm": 123.1}
        poses = dict(self.POSES, basket_cyl={})
        loop, log = self.make(["hold 1"], ["cyl", "cyl"], occupied=True, insp=insp, poses=poses)
        self.assertTrue(loop.step())
        self.assertEqual(log["jobs"], [("roller", "basket_cyl", "cylinder")])
        self.assertTrue(loop.step())                    # 롤러가 비었으니 기다리던 원기둥을 올린다
        self.assertEqual(log["jobs"][-1], ("pick_cyl", "roller", "cyl"))

    def test_idle_empties_finished_roller(self):
        insp = {"active": True, "done": True, "range_mm": 124.0, "need_mm": 123.1}
        loop, log = self.make(["feed"], [], occupied=True, insp=insp, poses=dict(self.POSES, basket_cyl={}))
        self.assertTrue(loop.step())
        self.assertEqual(log["jobs"], [("roller", "basket_cyl", "cylinder")])

    def test_unknown_waits_for_change_and_failure_stops(self):
        loop, log = self.make(["hold 1"], [None])
        self.assertTrue(loop.step())
        self.assertTrue(loop.step())                    # 같은 hold는 다시 구별하지 않는다
        self.assertEqual(len([m for m in log["said"] if "집지 않는다" in m]), 1)
        loop, log = self.make(["hold 1"], ["4_tank"], results=[1])
        self.assertFalse(loop.step())                   # 작업이 실패하면 멈춘다


if __name__ == "__main__":
    unittest.main()
