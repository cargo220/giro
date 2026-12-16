import unittest

import cell_jobs as cj

S = {"safe_z_mm": 150.0, "z_min_mm": 40.0, "feed_mm_min": 2000, "approach_mm": 20.0,
     "slow_feed_mm_min": 600, "grip_wait_sec": 0.5, "pick_z_mm": 55.0}
HERE = {"state": "Idle", "pose": {"x": 200.0, "y": 0.0, "z": 100.0, "a": 0.0, "b": 0.0, "c": 10.0}, "pump": 0}
POSES = {"rework": {"pose": {"x": 150.0, "y": 120.0, "z": 70.0, "a": 0.0, "b": 0.0, "c": 0.0}}}
CALIB = {"fit": {"range": {"x": [180.0, 280.0], "y": [-60.0, 60.0]}}}


class PlanJobTest(unittest.TestCase):
    def test_pick_place_sequence(self):
        steps = cj.plan_job({"op": "pick_place", "pick": {"x": 230.0, "y": 10.0, "z": 55.0},
                             "place": {"name": "rework"}}, HERE, S, POSES, CALIB, "line1")
        kinds = [st[0] for st in steps]
        self.assertEqual(kinds, ["move", "move", "move", "move", "pump", "sleep", "move",
                                 "move", "move", "move", "pump", "sleep", "pump", "move"])
        z = [st[1]["z"] for st in steps if st[0] == "move"]
        self.assertEqual(z, [150.0, 150.0, 75.0, 55.0, 150.0, 150.0, 90.0, 70.0, 150.0])
        self.assertEqual(steps[3][2], 600)                       # pick 높이로는 느리게
        self.assertEqual([st[1] for st in steps if st[0] == "pump"], ["on", "blow", "off"])
        self.assertEqual(steps[1][1]["c"], 10.0)                 # 좌표 pick은 지금 C를 유지, A B는 0

    def test_pick_place_carry_low(self):
        # carry_mm이 있으면 안전 높이까지 올라가지 않고, 집는·놓는 높이 가운데 높은 쪽 + carry로 들고 옮긴다
        poses = dict(POSES, roller={"pose": dict(POSES["rework"]["pose"], x=160.0, z=86.0)})
        cmd = {"op": "pick_place", "pick": {"x": 230.0, "y": 10.0, "z": 76.0}, "place": {"name": "roller"}}
        steps = cj.plan_job(cmd, HERE, dict(S, carry_mm=20.0), poses, CALIB, "line1")
        moves = [st for st in steps if st[0] == "move"]
        z = [m[1]["z"] for m in moves]
        # 처음 접근은 그대로(안전 높이 → pick 위 20 → pick), 들기 106 → 롤러 위 106 → 롤러, 놓고 안전 높이
        self.assertEqual(z, [150.0, 150.0, 96.0, 76.0, 106.0, 106.0, 86.0, 150.0])
        lift, carry = moves[4], moves[5]
        self.assertEqual((lift[1]["x"], lift[2]), (230.0, 600))  # 집은 자리에서 곧게, 천천히 든다
        self.assertEqual((carry[1]["x"], carry[1]["z"]), (160.0, 106.0))
        self.assertEqual([st[1] for st in steps if st[0] == "pump"], ["on", "blow", "off"])
        # 놓는 자리가 더 낮으면 들기 높이에서 놓는 자리 위 20 mm까지 한 번 더 내려간다
        low = dict(POSES, roller={"pose": dict(POSES["rework"]["pose"], x=160.0, z=40.0)})
        z2 = [st[1]["z"] for st in cj.plan_job(cmd, HERE, dict(S, carry_mm=20.0), low, CALIB, "line1") if st[0] == "move"]
        self.assertEqual(z2, [150.0, 150.0, 96.0, 76.0, 96.0, 96.0, 60.0, 40.0, 150.0])
        for bad in (0, -5, "abc"):
            with self.assertRaises(cj.JobRejected):
                cj.plan_job(cmd, HERE, dict(S, carry_mm=bad), poses, CALIB, "line1")

    def test_carry_floor_for_every_part(self):
        # 2026-12-15 현장: 패널(집기·놓기 50 안팎)을 + carry만큼만 들어 옮기다 롤러 위 원기둥(위 약 86)에 닿았다.
        # carry_z_mm이 있으면 무엇을 들든 그 높이 아래로는 옮기지 않는다. 처음 carry만큼은 천천히, 나머지는 빠르게 든다.
        poses = dict(POSES, poly_drop={"pose": dict(POSES["rework"]["pose"], x=160.0, z=49.6)})
        cmd = {"op": "pick_place", "pick": {"x": 230.0, "y": 10.0, "z": 50.6}, "place": {"name": "poly_drop"}}
        s = dict(S, safe_z_mm=74.9, carry_mm=20.0, carry_z_mm=130.0, travel_max_mm=130.0)
        moves = [st for st in cj.plan_job(cmd, HERE, s, poses, CALIB, "line1") if st[0] == "move"]
        z = [m[1]["z"] for m in moves]
        self.assertEqual(z[3:], [50.6, 70.6, 130.0, 130.0, 69.6, 49.6, 74.9])
        self.assertEqual((moves[4][1]["x"], moves[4][2]), (230.0, 600))    # 처음 20 mm는 천천히
        self.assertEqual((moves[5][1]["x"], moves[5][2]), (230.0, 2000))   # 130까지는 빠르게, 집은 자리에서 곧게
        # 원래 들기 높이가 더 높으면 그대로 쓴다
        lowfloor = dict(s, carry_z_mm=60.0)
        z2 = [st[1]["z"] for st in cj.plan_job(cmd, HERE, lowfloor, poses, CALIB, "line1") if st[0] == "move"]
        self.assertEqual(z2[3:6], [50.6, 70.6, 70.6])
        for bad in ("abc", 140.0):            # 숫자가 아니거나 조명 아래 상한(travel_max_mm)보다 높으면 받지 않는다
            with self.assertRaises(cj.JobRejected):
                cj.plan_job(cmd, HERE, dict(s, carry_z_mm=bad), poses, CALIB, "line1")

    def test_place_raised(self):
        # 2026-12-16 Lee: arm1이 바구니에 놓을 때마다 놓는 높이를 20 mm씩 올린다(패널이 쌓인다). place의 dz(mm)
        cmd = {"op": "pick_place", "pick": {"x": 230.0, "y": 10.0, "z": 55.0}, "place": {"name": "rework", "dz": 40.0}}
        z = [st[1]["z"] for st in cj.plan_job(cmd, HERE, S, POSES, CALIB, "line1") if st[0] == "move"]
        self.assertEqual(z, [150.0, 150.0, 75.0, 55.0, 150.0, 150.0, 130.0, 110.0, 150.0])   # 놓는 높이 70 + 40
        for bad in (-5.0, 200.0, "abc"):
            with self.assertRaises(cj.JobRejected):
                cj.plan_job(dict(cmd, place={"name": "rework", "dz": bad}), HERE, S, POSES, CALIB, "line1")

    def test_always_enters_from_above(self):
        # 안전 높이가 원기둥 꼭대기보다 낮아도(2026-12-10 arm2 74.9) 집는 자리에는 위에서 곧게 내려간다
        cmd = {"op": "pick_place", "pick": {"x": 230.0, "y": 10.0, "z": 76.0}, "place": {"name": "rework"}}
        for safe in (74.9, 150.0):
            for carry in (None, 20.0):
                s = dict(S, safe_z_mm=safe, carry_mm=carry)
                moves = [st[1] for st in cj.plan_job(cmd, HERE, s, POSES, CALIB, "line1") if st[0] == "move"]
                prev = HERE["pose"]
                for m in moves:
                    if (m["x"], m["y"]) != (prev["x"], prev["y"]):
                        # 옆으로 옮기는 이동은 출발·도착 높이가 같고(곧게 오르내린 뒤 옮긴다), 집는·놓는 높이 + 접근보다 낮지 않다
                        self.assertEqual(m["z"], prev["z"], (safe, carry, m))
                        self.assertGreaterEqual(m["z"], 70.0 + 20.0 - 1e-9)
                    prev = m
                i = next(k for k, m in enumerate(moves) if m["z"] == 76.0)
                self.assertEqual((moves[i - 1]["x"], moves[i - 1]["z"]), (230.0, 96.0))   # 집기 바로 앞은 바로 위 20 mm

    def test_saved_spot_with_offset(self):
        # 카메라가 본 부품이 기준 자리에서 비킨 만큼 저장한 자리를 옮겨 잡는다(높이·A B C는 그대로)
        poses = dict(POSES, pick_cyl={"pose": {"x": 60.0, "y": -195.0, "z": 76.6, "a": 0.7, "b": -4.9, "c": -100.0}})
        cmd = {"op": "pick_place", "pick": {"name": "pick_cyl", "offset": {"x": 1.5, "y": -3.0}}, "place": {"name": "rework"}}
        steps = cj.plan_job(cmd, HERE, S, poses, None, "line1")
        grab = [st[1] for st in steps if st[0] == "move" and st[1]["z"] == 76.6][0]
        self.assertEqual((grab["x"], grab["y"]), (61.5, -198.0))
        self.assertEqual((grab["a"], grab["b"], grab["c"]), (0.7, -4.9, -100.0))
        with self.assertRaises(cj.JobRejected):
            cj.plan_job(dict(cmd, pick={"name": "pick_cyl", "offset": {"x": 9.0, "y": 6.0}}), HERE, S, poses, None, "line1")
        with self.assertRaises(cj.JobRejected) as ctx:
            cj.plan_job(dict(cmd, pick={"name": "pick_cyl", "offset": {"x": "a", "y": 0}}), HERE, S, poses, None, "line1")
        self.assertIn("명령 형식", str(ctx.exception))

    def test_foreign_place_belt_held_only_while_placing(self):
        # 2026-12-16 Lee: arm2가 line1에서 일하는 내내 line2가 섰다. 남의 벨트 위에 놓을 때는 놓는 자리 위에 온 뒤에만
        # 그 벨트를 잡고, 놓고 올라오면 바로 푼다(release)
        poses = dict(POSES, poly_drop={"pose": dict(POSES["rework"]["pose"], x=170.0), "belt": "line2"},
                     roller={"pose": dict(POSES["rework"]["pose"], x=160.0), "belt": "line1"})
        cmd = {"op": "pick_place", "pick": {"x": 230.0, "y": 10.0, "z": 55.0, "belt": "line1"}, "place": {"name": "poly_drop"}}
        steps = cj.plan_job(cmd, HERE, S, poses, CALIB, "line1")
        kinds = [st[0] for st in steps]
        i, j = kinds.index("hold"), kinds.index("release")
        self.assertEqual((steps[i], steps[j]), (("hold", "line2"), ("release", "line2")))
        self.assertEqual((kinds.count("hold"), kinds.count("release")), (1, 1))
        before = steps[i - 1]
        self.assertEqual((before[0], before[1]["x"], before[1]["z"]), ("move", 170.0, 150.0))   # 놓는 자리 위 옮기는 높이에서
        self.assertIn("pump", kinds[:i])                                       # 집기·들고 옮기기는 잡기 전에
        self.assertEqual(kinds[j - 1], "move")                                 # 놓고 올라온 뒤에 푼다
        self.assertEqual(j, len(steps) - 1)
        same = cj.plan_job(dict(cmd, place={"name": "roller"}), HERE, S, poses, CALIB, "line1")
        self.assertNotIn("hold", [st[0] for st in same])          # 자기 벨트는 잡지 않는다(펌웨어가 차례로 실행)

    def test_foreign_pick_belt_held_from_start(self):
        poses = dict(POSES, poly_drop={"pose": dict(POSES["rework"]["pose"], x=170.0), "belt": "line2"})
        steps = cj.plan_job({"op": "pick_place", "pick": {"name": "poly_drop"}, "place": {"name": "rework"}},
                            HERE, S, poses, None, "line1")
        self.assertEqual(steps[0], ("hold", "line2"))                          # 남의 벨트에서 집으면 처음부터 잡는다
        self.assertNotIn("release", [st[0] for st in steps])                   # 작업이 끝날 때 푼다

    def test_rejections(self):
        pick = {"op": "pick_place", "pick": {"x": 230.0, "y": 10.0, "z": 55.0}, "place": {"name": "rework"}}
        cases = [
            (pick, dict(S, z_min_mm=None), CALIB, "하한"),
            (pick, dict(S, safe_z_mm=None), CALIB, "안전 높이"),
            (pick, S, None, "보정"),
            (dict(pick, pick={"x": 400.0, "y": 10.0, "z": 55.0}), S, CALIB, "보정 범위"),
            (dict(pick, pick={"x": 230.0, "y": 10.0, "z": 30.0}), S, CALIB, "하한"),
            (dict(pick, place={"name": "없는자리"}), S, CALIB, "자리"),
            ({"op": "jog", "dz": -70.0}, S, CALIB, "하한"),
            ({"op": "fly"}, S, CALIB, "모르는"),
        ]
        for cmd, s, calib, word in cases:
            with self.assertRaises(cj.JobRejected) as ctx:
                cj.plan_job(cmd, HERE, s, POSES, calib, "line1")
            self.assertIn(word, str(ctx.exception))

    def test_jog_joint(self):
        steps = cj.plan_job({"op": "jog_joint", "joint": 2, "deg": -5.0}, HERE, S, POSES, None, "line1")
        self.assertEqual(steps, [("jog_joint", 2, -5.0, 600)])
        with self.assertRaises(cj.JobRejected):
            cj.plan_job({"op": "jog_joint", "joint": 7, "deg": 5.0}, HERE, S, POSES, None, "line1")

    def test_jog_allowed_without_z_min(self):
        steps = cj.plan_job({"op": "jog", "dz": -70.0}, HERE, dict(S, z_min_mm=None), POSES, None, "line1")
        self.assertEqual(steps, [("jog", 0.0, 0.0, -70.0, 0.0, 2000)])

    def test_move_by_name_goes_via_safe_z(self):
        steps = cj.plan_job({"op": "move", "name": "rework"}, HERE, S, POSES, None, "line1")
        self.assertEqual([st[1]["z"] for st in steps], [150.0, 150.0, 70.0])

    def test_move_from_high_does_not_go_diagonal(self):
        # 2026-12-14: 원점(Z 195.7)에서 g pick_cyl로 가면 대각선으로 내려가며 다가갔다. 낮춘 위 조명에 닿지 않게
        # 상한(travel_max_mm)까지 제자리에서 곧게 내려온 뒤 옮기고, 목표 위에서 곧게 내린다.
        home = dict(HERE, pose=dict(HERE["pose"], x=198.7, y=0.0, z=195.7))
        steps = cj.plan_job({"op": "move", "name": "rework"}, home, dict(S, travel_max_mm=160.0), POSES, None, "line1")
        moves = [st[1] for st in steps if st[0] == "move"]
        self.assertEqual([m["z"] for m in moves], [160.0, 160.0, 70.0])
        self.assertEqual((moves[0]["x"], moves[0]["y"]), (198.7, 0.0))           # 제자리
        self.assertEqual((moves[1]["x"], moves[1]["y"]), (moves[2]["x"], moves[2]["y"]))   # 목표 바로 위에서 곧게

    def test_leaving_a_low_spot_lifts_by_approach_first(self):
        # 2026-12-14: pick_cyl(Z 73.9)에서 g poly_drop으로 가면 1 mm만 들고 옆으로 가 컵이 원기둥을 끌어 돌렸다
        s = dict(S, safe_z_mm=74.9, approach_mm=20.0, travel_max_mm=106.0)
        at_cyl = dict(HERE, pose=dict(HERE["pose"], x=45.7, y=-189.0, z=73.9))
        poses = {"poly_drop": {"pose": dict(POSES["rework"]["pose"], x=193.7, y=-70.0, z=51.4)}}
        steps = cj.plan_job({"op": "move", "name": "poly_drop"}, at_cyl, s, poses, None, "line1")
        moves = [st[1] for st in steps if st[0] == "move"]
        self.assertEqual((moves[0]["x"], moves[0]["y"], moves[0]["z"]), (45.7, -189.0, 93.9))   # 제자리에서 20 mm 곧게 든다
        self.assertEqual(moves[1]["z"], 93.9)
        self.assertEqual(moves[2]["z"], 51.4)
        # 롤러(86.2)에서 떠날 때는 상한(106) 때문에 106까지만 든다
        on_roller = dict(HERE, pose=dict(HERE["pose"], z=86.2))
        steps = cj.plan_job({"op": "move", "name": "poly_drop"}, on_roller, s, poses, None, "line1")
        self.assertEqual(steps[0][1]["z"], 106.0)

    def test_state_gates(self):
        for state, op, word in [("Hold", "home", "Hold"), ("Idle", "resume", "Hold일 때만"),
                                ("Alarm", "move", "Alarm"), ("Hold", "jog", "Hold")]:
            with self.assertRaises(cj.JobRejected) as ctx:
                cj.plan_job({"op": op, "name": "rework"}, dict(HERE, state=state), S, POSES, None, "line1")
            self.assertIn(word, str(ctx.exception))
        self.assertEqual(cj.plan_job({"op": "home"}, dict(HERE, state="Alarm"), S, POSES, None, "line1"), [("home",)])
        with self.assertRaises(cj.JobRejected):
            cj.plan_job({"op": "move", "name": "rework"}, None, S, POSES, None, "line1")   # 답 없음

    def test_saved_pose_needs_all_axes(self):
        partial = {k: v for k, v in POSES["rework"]["pose"].items() if k != "a"}
        poses = dict(POSES, partial={"pose": partial}, bad={"pose": dict(POSES["rework"]["pose"], b="0")})
        coord = {"x": 230.0, "y": 10.0, "z": 55.0}
        cases = [({"op": "move", "name": "partial"}, "저장한 자리 partial에 a이 없다"),
                 ({"op": "move", "name": "bad"}, "저장한 자리 bad에 b이 없다"),
                 ({"op": "pick_place", "pick": {"name": "partial"}, "place": {"name": "rework"}},
                  "저장한 자리 partial에 a이 없다"),
                 ({"op": "pick_place", "pick": coord, "place": {"name": "bad"}}, "저장한 자리 bad에 b이 없다")]
        for cmd, reason in cases:
            with self.assertRaises(cj.JobRejected) as ctx:
                cj.plan_job(cmd, HERE, S, poses, CALIB, "line1")
            self.assertEqual(str(ctx.exception), reason)

    def test_heights_above_safe_z(self):
        pick = {"op": "pick_place", "pick": {"x": 230.0, "y": 10.0, "z": 55.0}, "place": {"name": "rework"}}
        high = dict(HERE, pose=dict(HERE["pose"], z=200.0))
        steps = cj.plan_job(pick, high, S, POSES, CALIB, "line1")
        self.assertEqual(steps[0][1]["z"], 220.0)                # 상한이 없으면 지금 + 접근까지 곧게 든다
        steps = cj.plan_job(pick, high, dict(S, travel_max_mm=160.0), POSES, CALIB, "line1")
        self.assertEqual(steps[0][1]["z"], 160.0)                # 상한(위 조명 아래)이 있으면 그 높이로 곧게 내려온다
        # 목표가 safe보다 높으면 옆으로는 목표 높이에서 옮긴다
        poses = {"top": {"pose": dict(POSES["rework"]["pose"], z=180.0)}}
        steps = cj.plan_job({"op": "move", "name": "top"}, HERE, S, poses, None, "line1")
        self.assertEqual([st[1]["z"] for st in steps], [200.0, 200.0, 180.0])   # 목표 + 접근까지 곧게 올라 옮긴 뒤 내린다
        steps = cj.plan_job({"op": "move", "name": "top"}, high, S, poses, None, "line1")
        self.assertEqual([st[1]["z"] for st in steps], [220.0, 220.0, 180.0])   # 떠나는 자리에서도 접근만큼 든다
        steps = cj.plan_job(dict(pick, place={"name": "top"}), HERE, S, poses, CALIB, "line1")
        z = [st[1]["z"] for st in steps if st[0] == "move"]
        # 놓는 자리가 안전 높이보다 높으면 놓는 높이 + 접근(200)까지 곧게 들고 옮겨 곧게 내려간다
        self.assertEqual(z, [150.0, 150.0, 75.0, 55.0, 200.0, 200.0, 180.0, 200.0])

    def test_malformed_commands_are_rejected(self):
        good = {"x": 230.0, "y": 10.0, "z": 55.0}
        cases = [
            {"op": "pick_place", "place": {"name": "rework"}},
            {"op": "pick_place", "pick": {"x": 230.0, "y": 10.0}, "place": {"name": "rework"}},
            {"op": "pick_place", "pick": dict(good, x="abc"), "place": {"name": "rework"}},
            {"op": "pick_place", "pick": good},
            {"op": "move"},
            {"op": "move", "pose": {"x": 200.0}},
            {"op": "jog_joint", "joint": 2},
            {"op": "jog", "dx": "abc"},
            {"op": "jog_joint", "joint": "x", "deg": 1.0},
            {"op": "jog_joint", "joint": 2, "deg": None},
        ]
        for cmd in cases:
            with self.assertRaises(cj.JobRejected, msg=str(cmd)):
                cj.plan_job(cmd, HERE, S, POSES, CALIB, "line1")

    def test_non_finite_numbers_are_rejected(self):
        for bad in (float("nan"), float("inf"), float("-inf")):
            good = {"x": 230.0, "y": 10.0, "z": 55.0}
            cases = [
                {"op": "pick_place", "pick": dict(good, z=bad), "place": {"name": "rework"}},
                {"op": "pick_place", "pick": dict(good, x=bad), "place": {"name": "rework"}},
                {"op": "move", "pose": {"x": 200.0, "y": 0.0, "z": bad}},
                {"op": "move", "pose": {"x": 200.0, "y": 0.0, "z": 90.0, "c": bad}},
                {"op": "jog", "dz": bad},
                {"op": "jog", "dx": bad},
                {"op": "jog_joint", "joint": 1, "deg": bad},
            ]
            for cmd in cases:
                for s in (S, dict(S, z_min_mm=None)):
                    with self.assertRaises(cj.JobRejected, msg=str(cmd)) as ctx:
                        cj.plan_job(cmd, HERE, s, POSES, CALIB, "line1")
                    if s is S:
                        self.assertIn("명령 형식", str(ctx.exception))


    # ----- 마지막 리뷰 고침 -----

    def test_move_to_foreign_belt_spot_stops_at_safe_height(self):
        poses = dict(POSES, poly_drop={"pose": dict(POSES["rework"]["pose"], x=170.0), "belt": "line2"})
        steps = cj.plan_job({"op": "move", "name": "poly_drop"}, HERE, S, poses, None, "line1")
        self.assertEqual(steps[0], ("note", "남의 벨트 위 자리라 안전 높이에서 멈춘다"))
        self.assertNotIn("hold", [st[0] for st in steps])          # 안전 높이 아래로 가지 않으니 잡지 않는다
        moves = [st[1] for st in steps if st[0] == "move"]
        self.assertEqual([m["z"] for m in moves], [150.0, 150.0])  # 내려가지 않는다
        self.assertEqual((moves[-1]["x"], moves[-1]["y"]), (170.0, 120.0))

    def test_move_to_own_belt_or_untagged_spot_unchanged(self):
        poses = dict(POSES, roller={"pose": dict(POSES["rework"]["pose"], x=160.0), "belt": "line1"})
        for name in ("roller", "rework"):
            steps = cj.plan_job({"op": "move", "name": name}, HERE, S, poses, None, "line1")
            self.assertEqual([st[0] for st in steps], ["move", "move", "move"])
            self.assertEqual([st[1]["z"] for st in steps], [150.0, 150.0, 70.0])

    def test_move_to_foreign_spot_above_safe_height_reaches_it(self):
        poses = {"high": {"pose": dict(POSES["rework"]["pose"], z=180.0), "belt": "line2"}}
        steps = cj.plan_job({"op": "move", "name": "high"}, HERE, S, poses, None, "line1")
        self.assertEqual([st[0] for st in steps], ["move", "move", "move"])   # 안전 높이 위라 그 자리까지 간다
        self.assertEqual(steps[-1][1]["z"], 180.0)

    def test_pick_place_on_foreign_belt_still_holds_and_descends(self):
        poses = dict(POSES, poly_drop={"pose": dict(POSES["rework"]["pose"], x=170.0), "belt": "line2"})
        steps = cj.plan_job({"op": "pick_place", "pick": {"name": "rework"}, "place": {"name": "poly_drop"}},
                            HERE, S, poses, None, "line1")
        self.assertIn(("hold", "line2"), steps)
        self.assertNotIn("note", [st[0] for st in steps])
        self.assertEqual([st[1]["z"] for st in steps if st[0] == "move"][-2], 70.0)

    def test_first_lift_keeps_current_a_b(self):
        tilted = dict(HERE, pose=dict(HERE["pose"], a=5.0, b=-3.0))
        steps = cj.plan_job({"op": "move", "name": "rework"}, tilted, S, POSES, None, "line1")
        self.assertEqual((steps[0][1]["a"], steps[0][1]["b"], steps[0][1]["c"]), (5.0, -3.0, 10.0))
        self.assertEqual((steps[1][1]["a"], steps[1][1]["b"]), (0.0, 0.0))     # 그다음부터는 목표의 a b
        pick = {"op": "pick_place", "pick": {"x": 230.0, "y": 10.0, "z": 55.0}, "place": {"name": "rework"}}
        steps = cj.plan_job(pick, tilted, S, POSES, CALIB, "line1")
        self.assertEqual((steps[0][1]["a"], steps[0][1]["b"]), (5.0, -3.0))
        self.assertEqual((steps[1][1]["a"], steps[1][1]["b"]), (0.0, 0.0))

    def test_blow_time_is_fixed_half_second(self):
        pick = {"op": "pick_place", "pick": {"x": 230.0, "y": 10.0, "z": 55.0}, "place": {"name": "rework"}}
        steps = cj.plan_job(pick, HERE, dict(S, grip_wait_sec=1.2), POSES, CALIB, "line1")
        self.assertEqual([st[1] for st in steps if st[0] == "sleep"], [1.2, 0.5])   # 흡착 뒤 기다림, 불기


class SettingsTest(unittest.TestCase):
    def test_defaults_and_arm_override(self):
        cfg = {"safe_z_mm": 150.0, "arms": {"arm1": {"z_min_mm": 40.0, "pick_z_mm": {"": 55.0, "cyl": 60.0}}}}
        s = cj.settings(cfg, "arm1")
        self.assertEqual((s["safe_z_mm"], s["z_min_mm"]), (150.0, 40.0))
        self.assertEqual((s["approach_mm"], s["slow_feed_mm_min"], s["grip_wait_sec"]), (20.0, 600, 0.5))
        self.assertEqual(s["pick_z_mm"], {"": 55.0, "cyl": 60.0})
        self.assertIsNone(cj.settings({}, "arm1")["pick_z_mm"])


if __name__ == "__main__":
    unittest.main()
