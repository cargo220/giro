import unittest
from unittest import mock

import conveyor
from cell_core import CellController
from tests.fake_mirobot import FakeClock, FakeSerial
from tests.test_cell_jobs import CALIB, POSES, S
from tests import temp_cell_state  # noqa: E402

setUpModule, tearDownModule = temp_cell_state()

TICK = 0.05


def run(ctrl, clock, sec):
    """가짜 시계를 0.05초씩 밀며 tick()을 부른다. 실제로 기다리지 않는다."""
    for _ in range(int(round(sec / TICK))):
        clock.advance(TICK)
        ctrl.tick()


PICK = {"x": 230.0, "y": 10.0, "z": 55.0}
POSES_FOREIGN = dict(POSES, poly_drop={"pose": POSES["rework"]["pose"], "belt": "line2"})
# 처음부터 남의 벨트를 잡는 작업: 남의 벨트 위 자리에서 집는다. move는 남의 벨트 위 자리로 내려가지 않아 잡지 않고,
# 남의 벨트 위에 놓기만 하는 작업은 놓는 자리 위에 와서야 잡으니(2026-12-16) 잡기 이어 가기 시험은 이것으로 한다.
PLACE_FOREIGN = {"op": "pick_place", "pick": {"name": "poly_drop"}, "place": {"name": "rework"}}


class CellCoreTest(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.ser = FakeSerial(self.clock)
        self.cfg = {"arms": {"arm1": dict(S)}}
        self.ctrl = CellController(self.ser, "line1", "arm1", lambda: self.cfg, lambda: POSES,
                                   lambda *a: CALIB, clock=self.clock, sleep=self.clock.advance)

    def test_start_sends_only_status(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        ser.pump = 1000
        run(ctrl, clock, 1.0)
        self.assertEqual(set(ser.log), {"?"})

    def test_pick_place_runs_steps_in_order(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2)
        self.assertIsNone(ctrl.submit({"id": "a", "op": "pick_place", "pick": dict(PICK),
                                       "place": {"name": "rework"}}))
        run(ctrl, clock, 15.0)
        sent = [c for c in ser.log if c != "?"]
        self.assertEqual(sum(c.startswith("M20 G90") for c in sent), 9)
        i = next(i for i, c in enumerate(sent) if "Z55.00" in c)
        self.assertEqual(sent[i + 1], "M3 S1000")                # pick 높이에 닿은 바로 다음이 흡착
        self.assertEqual(ctrl.pop_done(), [{"id": "a", "op": "pick_place", "ok": True, "reason": ""}])
        self.assertEqual(ser.pump, 0)

    def test_arm_waits_for_own_belt_to_stop(self):
        # 2026-12-15 현장: 롤러 검사(벨트가 M21 D 조각으로 도는 중)가 끝나자 sort loop가 롤러 → basket_cyl을 시켰다.
        # 라인은 arm_busy를 보고 0.15초 뒤에야 벨트를 세웠고, 그 사이 보낸 팔 이동(M20)을 컨트롤러가 하지 않아
        # "목표에 닿지 않았다: Info,M20: Cartesian mode start.."로 실패했다. 팔 이동은 자기 벨트가 선 뒤에만 보낸다.
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2); ctrl.speed(40); run(ctrl, clock, 0.5)       # 벨트가 도는 중
        self.assertIsNone(ctrl.submit({"id": "p", "op": "pick_place", "pick": dict(PICK),
                                       "place": {"name": "rework"}}))      # 벨트가 돌아도 받는다
        run(ctrl, clock, 20.0)
        sent = [c for c, _ in ser.history]
        first_arm = next(i for i, c in enumerate(sent) if c.startswith("M20 "))
        self.assertFalse(any(c.startswith("M21 G91 G01 D") for c in sent[first_arm:]))   # 팔이 일하는 동안 벨트 조각 없음
        pose_at_pump = next(p for c, p in ser.history if c == "M3 S1000")
        self.assertAlmostEqual(pose_at_pump["z"], 55.0, places=1)         # pick 높이에 도착한 뒤에만 흡착
        self.assertTrue(ctrl.pop_done()[0]["ok"])
        self.assertEqual(ctrl.value, 0)                                   # 다시 돌리기는 라인이 정한다

    def test_arm_starts_at_once_when_belt_is_still(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.5)
        self.assertIsNone(ctrl.submit({"id": "m", "op": "move", "name": "rework"}))
        run(ctrl, clock, 0.1)
        self.assertTrue(any(c.startswith("M20 ") for c in ser.log))

    def test_second_job_rejected_while_busy(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2)
        self.assertIsNone(ctrl.submit({"id": "1", "op": "jog", "dx": 5.0}))
        self.assertIn("작업 중", ctrl.submit({"id": "2", "op": "jog", "dx": 5.0}))
        run(ctrl, clock, 2.0)
        self.assertEqual(sum(c.startswith("M20 G91") for c in ser.log), 1)

    def test_belt_commands_apply_during_job(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2)
        ctrl.submit({"id": "1", "op": "move", "name": "rework"}); run(ctrl, clock, 0.1)
        self.assertEqual(ctrl.move(-30.0), "ok")                 # 작업 중에도 바로
        run(ctrl, clock, 0.2)
        self.assertIn("M21 G91 G01 D-30.00 F900", ser.log)
        self.assertEqual(ctrl.stop(), "ok")

    def test_rejected_move_fails_job_with_controller_line(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2); ser.reject_next = "Error,A102,Soft limit:X"
        ctrl.submit({"id": "r", "op": "jog", "dx": 300.0}); run(ctrl, clock, 1.0)
        done = ctrl.pop_done()[0]
        self.assertFalse(done["ok"]); self.assertIn("Soft limit", done["reason"])

    def test_sding_halts(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2); ser.sding = True
        ctrl.submit({"id": "1", "op": "jog", "dx": 5.0}); run(ctrl, clock, 1.0)
        n = len(ser.log); ctrl.speed(40); run(ctrl, clock, 1.0)
        self.assertEqual(set(ser.log[n:]), {"?"})
        self.assertTrue(ctrl.arm_state()["halted"])
        self.assertFalse(ctrl.pop_done()[0]["ok"])

    def test_hold_blocks_home_and_resume_releases(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        ser.state = "Hold"; run(ctrl, clock, 0.2)
        self.assertIn("Hold", ctrl.submit({"id": "1", "op": "home"}))
        self.assertIsNone(ctrl.submit({"id": "2", "op": "resume"})); run(ctrl, clock, 1.0)
        self.assertIn("~", ser.log); self.assertEqual(ctrl.arm_state()["state"], "Idle")

    def test_stop_drops_remaining_steps(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2)
        ctrl.submit({"id": "1", "op": "move", "name": "rework"}); run(ctrl, clock, 0.1)
        ctrl.submit({"id": "s", "op": "stop"}); run(ctrl, clock, 3.0)
        self.assertEqual(sum(c.startswith("M20 G90") for c in ser.log), 1)
        done = {d["id"]: d for d in ctrl.pop_done()}
        self.assertEqual((done["1"]["ok"], done["1"]["reason"]), (False, "멈춤")); self.assertTrue(done["s"]["ok"])

    def test_broken_status_line_keeps_controller(self):
        # 2026-12-15 현장: 깨진 상태 줄 하나로 "내부 오류로 포트를 놓는다"(float) → Disconnected가 됐다. 그 줄만 버린다
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2)
        ser._reply("<Idle,Angle(ABCDXYZ):0.000,0.000,0.000,674.4.18,0.000,0.000,0.000,"
                   "Cartesian coordinate(XYZ RxRyRz):198.670,0.000,230.720,0.000,0.000,0.000,Pump PWM:0,Valve PWM:0>")
        run(ctrl, clock, 0.2)
        self.assertNotEqual(ctrl.arm_state()["state"], "Disconnected")
        self.assertIsNone(ctrl.submit({"id": "j", "op": "jog", "dx": 5.0})); run(ctrl, clock, 2.0)
        self.assertTrue(ctrl.pop_done()[0]["ok"])

    def test_no_status_rejects_job(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        ser.silent = True; run(ctrl, clock, 1.5)
        self.assertEqual(ctrl.arm_state()["state"], "NoReply")
        self.assertIn("답하지 않는다", ctrl.submit({"id": "1", "op": "jog", "dx": 5.0}))
        self.assertEqual(ctrl.speed(40), "")

    def test_serial_error_marks_disconnected(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2); ser.fail = True; run(ctrl, clock, 0.2)
        self.assertEqual(ctrl.arm_state()["state"], "Disconnected"); self.assertFalse(ctrl.moving)
        self.assertIn("포트", ctrl.submit({"id": "1", "op": "jog", "dx": 5.0}))

    def test_close_mid_job_sends_nothing_more(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2)
        ctrl.submit({"id": "a", "op": "pick_place", "pick": dict(PICK), "place": {"name": "rework"}})
        run(ctrl, clock, 0.3); ctrl.close(); n = len(ser.log)
        run(ctrl, clock, 2.0)                                    # 닫힌 뒤 tick()은 아무것도 하지 않는다
        self.assertEqual(len(ser.log), n); self.assertNotIn("M3 S0", ser.log)

    def test_own_belt_hold_defers_and_reports_stopped(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2); ctrl.speed(40); run(ctrl, clock, 0.5)
        ctrl.hold("arm2")
        self.assertEqual(ctrl.speed(60), "deferred")
        self.assertFalse(ctrl.hold_state()["stopped"])           # 아직 0.3초 안 지남
        for _ in range(20):
            ctrl.hold("arm2"); run(ctrl, clock, 0.1)
        self.assertEqual(ctrl.hold_state(), {"line": "line1", "held_by": ["arm2"], "stopped": True})
        n = sum(c.startswith("M21") for c in ser.log)
        ctrl.release("arm2"); run(ctrl, clock, 0.5)
        self.assertGreater(sum(c.startswith("M21") for c in ser.log), n)   # 들고 있던 속도 60이 적용됐다

    def test_hold_lease_expires_and_resumes_previous_speed(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2); ctrl.speed(40); run(ctrl, clock, 0.5)
        ctrl.hold("arm2"); run(ctrl, clock, 1.6)
        self.assertEqual(ctrl.hold_state()["held_by"], [])
        n = sum(c.startswith("M21") for c in ser.log); run(ctrl, clock, 0.5)
        self.assertGreater(sum(c.startswith("M21") for c in ser.log), n)   # 잡히기 전 속도 40으로 다시 돈다

    def test_hold_step_waits_then_times_out(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        calls = []
        ctrl.request_hold = lambda line, holder, on: calls.append((line, holder, on))
        ctrl.foreign_held = lambda line, holder: False
        ctrl.load_poses = lambda: POSES_FOREIGN
        run(ctrl, clock, 0.2)
        ctrl.submit(dict(PLACE_FOREIGN, id="h")); run(ctrl, clock, 2.5)
        self.assertFalse(any(c.startswith("M20") for c in ser.log))          # 벨트가 안 서서 움직이지 않았다
        self.assertIn("세우지 못했다", ctrl.pop_done()[0]["reason"])
        self.assertGreaterEqual(sum(1 for c in calls if c[2]), 4)             # 0.5초마다 다시 요청
        self.assertEqual(calls[-1], ("line2", "arm1", False))                # 끝나면 놓는다

    def test_hold_step_proceeds_when_granted(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        ctrl.request_hold = lambda line, holder, on: None
        ctrl.foreign_held = lambda line, holder: True
        ctrl.load_poses = lambda: POSES_FOREIGN
        run(ctrl, clock, 0.2)
        ctrl.submit(dict(PLACE_FOREIGN, id="h")); run(ctrl, clock, 15.0)
        self.assertTrue(ctrl.pop_done()[0]["ok"])

    def test_belt_chunk_matches_old_step(self):
        cmd, target, direction = conveyor.belt_chunk(40, "Idle", 0.0, None, 0)
        self.assertEqual(cmd, b"M21 G91 G01 D4.00 F960\r\n"); self.assertEqual((target, direction), (4.0, 1))

    # ----- 브리프 밖에서 더한 시험(지시 R2, submit은 예외를 내지 않는다, 단계 규칙) -----

    def test_pick_part_chooses_calibration(self):
        ctrl, clock = self.ctrl, self.clock
        parts = []
        ctrl.load_calib = lambda part: parts.append(part) or CALIB
        run(ctrl, clock, 0.2)
        self.assertIsNone(ctrl.submit({"id": "c", "op": "pick_place", "pick": dict(PICK, part="cyl"),
                                       "place": {"name": "rework"}}))
        run(ctrl, clock, 15.0)
        self.assertEqual(parts, ["cyl"])
        self.assertIsNone(ctrl.submit({"id": "d", "op": "pick_place", "pick": dict(PICK),
                                       "place": {"name": "rework"}}))
        self.assertEqual(parts, ["cyl", ""])                     # 부품 이름이 없으면 기본 보정

    def test_submit_never_raises(self):
        ctrl, clock = self.ctrl, self.clock
        run(ctrl, clock, 0.2)
        for cmd in ({"id": "o", "op": "jog", "dx": 10 ** 400}, "not a dict", {"id": "k", "op": "move"}):
            self.assertIsInstance(ctrl.submit(cmd), str)
        done = ctrl.pop_done()
        self.assertEqual([d["ok"] for d in done], [False, False, False])
        self.assertEqual(done[0]["id"], "o")

    def test_controller_without_arm_rejects_arm_jobs(self):
        ctrl = CellController(self.ser, "line2", None, lambda: self.cfg, lambda: POSES,
                              lambda *a: CALIB, clock=self.clock)
        run(ctrl, self.clock, 0.2)
        self.assertIn("팔이 없다", ctrl.submit({"id": "1", "op": "jog", "dx": 5.0}))
        self.assertEqual(ctrl.speed(40), "ok")
        self.assertIsNone(ctrl.arm_state()["arm"])

    def test_jog_joint_finishes_on_joint_arrival(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2)
        self.assertIsNone(ctrl.submit({"id": "j", "op": "jog_joint", "joint": 2, "deg": -5.0}))
        run(ctrl, clock, 1.0)
        self.assertIn("M21 G91 G01 Y-5.00 F600", ser.log)
        self.assertEqual(ctrl.pop_done(), [{"id": "j", "op": "jog_joint", "ok": True, "reason": ""}])

    def test_move_without_arrival_times_out(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2)
        ctrl.submit({"id": "t", "op": "jog", "dx": 5.0}); run(ctrl, clock, 0.05)
        ser.silent = True                                        # 보낸 뒤로 상태 줄이 끊긴다
        run(ctrl, clock, 9.0)
        self.assertEqual(ctrl.pop_done(), [])                    # 시간으로 자르지 않는다(2026-12-15 Lee)
        run(ctrl, clock, 2.0)
        self.assertIn("상태를 알리지 않았다", ctrl.pop_done()[0]["reason"])   # 10초 넘게 답이 없으면 실패

    def test_slow_move_has_no_time_limit(self):
        # 2026-12-15 현장: 롤러 쪽에서 바구니 쪽으로 크게 도는 긴 이동이 "거리 ÷ 속도 + 5초"를 넘겨 실패했다.
        # 팔이 움직이는 동안은 기다린다.
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2)
        with mock.patch("cell_core.TIMEOUT_MARGIN_SEC", -100.0):       # 예전 기한이면 바로 실패했을 이동
            ctrl.submit({"id": "s", "op": "jog", "dx": 30.0}); run(ctrl, clock, 5.0)
        self.assertEqual(ctrl.pop_done(), [{"id": "s", "op": "jog", "ok": True, "reason": ""}])

    def test_arm_that_stops_moving_fails(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2)
        ctrl.submit({"id": "f", "op": "jog", "dx": 30.0}); run(ctrl, clock, 0.05)
        ser.freeze("Run")                                        # Run이라고 답하지만 팔이 서 버렸다
        run(ctrl, clock, 9.0)
        self.assertEqual(ctrl.pop_done(), [])
        run(ctrl, clock, 2.0)
        self.assertIn("움직이지 않았다", ctrl.pop_done()[0]["reason"])

    def test_blocked_state_mid_job_sends_no_step(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2)
        ctrl.submit({"id": "b", "op": "jog", "dx": 5.0}); ser.state = "Hold"
        run(ctrl, clock, 0.5)
        self.assertFalse(any(c.startswith("M20") for c in ser.log))
        self.assertIn("Hold", ctrl.pop_done()[0]["reason"])

    def test_belt_home_not_sent_if_hold_arrives(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2)
        self.assertEqual(ctrl.home(), "ok"); ser.state = "Hold"; run(ctrl, clock, 0.2)
        self.assertNotIn("$H", ser.log)                          # 받은 뒤 Hold가 되면 보내지 않는다
        ser.state = "Idle"; run(ctrl, clock, 0.1)
        self.assertEqual(ctrl.home(), "ok"); run(ctrl, clock, 0.1)
        self.assertIn("$H", ser.log); self.assertTrue(ctrl.moving)
        self.assertEqual(ctrl.speed(40), "home")

    # ----- 고침 1회차(리뷰 판정) -----

    def test_jog_after_belt_distance_move_succeeds(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2); self.assertEqual(ctrl.move(300.0), "ok"); run(ctrl, clock, 0.2)
        self.assertIsNone(ctrl.submit({"id": "j", "op": "jog", "dx": 5.0}))
        run(ctrl, clock, 8.0)
        self.assertEqual(ctrl.pop_done(), [])                    # 같은 줄의 벨트 이동(20초) 뒤에 선 팔을 기다린다
        run(ctrl, clock, 15.0)
        self.assertEqual(ctrl.pop_done(), [{"id": "j", "op": "jog", "ok": True, "reason": ""}])
        self.assertAlmostEqual(ser.pose["x"], 198.67 + 5.0, places=2)

    def test_place_on_foreign_belt_holds_only_while_placing(self):
        # 2026-12-16 Lee: arm2가 line1에서 일하는 내내 line2가 섰다. 놓는 자리 위에 와서 잡고, 놓고 올라오면 푼다
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        calls = []
        ctrl.request_hold = lambda line, holder, on: calls.append((clock(), on, len(ser.history)))
        ctrl.foreign_held = lambda line, holder: True
        ctrl.load_poses = lambda: POSES_FOREIGN
        run(ctrl, clock, 0.2)
        self.assertIsNone(ctrl.submit({"id": "p", "op": "pick_place", "pick": {"name": "rework"},
                                       "place": {"name": "poly_drop"}}))
        run(ctrl, clock, 30.0)
        self.assertTrue(ctrl.pop_done()[0]["ok"])
        sent = [c for c, _ in ser.history]
        first_on = min(n for _, on, n in calls if on)
        off = [n for _, on, n in calls if not on]
        self.assertIn("M3 S1000", sent[:first_on])                     # 집은 뒤에야 잡는다
        self.assertEqual(len(off), 1)
        self.assertIn("M3 S500", sent[:off[0]])                        # 불어서 놓은 뒤에 푼다

    def test_failed_foreign_job_keeps_hold_while_arm_move_queued(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        self.cfg["arms"]["arm1"]["safe_z_mm"] = 260.0             # 첫 올림이 실제로 움직이게 한다(지금 230.7 + 접근 20보다 높게)
        calls = []
        ctrl.request_hold = lambda line, holder, on: calls.append((clock(), line, on))
        ctrl.foreign_held = lambda line, holder: True
        ctrl.load_poses = lambda: POSES_FOREIGN
        run(ctrl, clock, 0.2)
        with mock.patch("cell_core.STALL_SEC", -1.0):          # 팔이 가는 중인데 멈춘 것으로 보고 실패하게 한다
            ctrl.submit(dict(PLACE_FOREIGN, id="h"))
            done = []
            while not done and clock() < 5.0:
                run(ctrl, clock, TICK)
                done = ctrl.pop_done()
        self.assertFalse(done[0]["ok"])
        self.assertEqual([q["kind"] for q in ser._queue], ["arm"])          # 팔 이동이 아직 줄에 있다
        failed_at = clock()
        moved_at = None
        while clock() < 25.0:
            run(ctrl, clock, TICK)
            if moved_at is None and abs(ser.pose["z"] - 260.0) < 0.01:
                moved_at = clock()
        releases = [t for t, line, on in calls if not on]
        self.assertIsNotNone(moved_at)
        self.assertEqual(len(releases), 1)
        self.assertGreaterEqual(releases[0], moved_at + 1.5 - 1e-6)   # 팔이 다 움직이고 1.5초 그대로인 뒤에 놓는다
        renew = [t for t, line, on in calls if on and failed_at < t < releases[0]]
        self.assertGreaterEqual(len(renew), int((releases[0] - failed_at) / 0.5) - 1)   # 그동안 0.5초마다 잡기를 이었다

    def test_bad_step_fails_only_that_job(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2); ctrl.speed(40); run(ctrl, clock, 0.2)
        bad = [("move", {"x": 200.0, "y": 0.0, "z": 150.0}, 2000)]           # a b c가 빠진 단계
        with mock.patch("cell_core.cell_jobs.plan_job", return_value=bad):
            self.assertIsNone(ctrl.submit({"id": "x", "op": "move", "name": "rework"}))
        run(ctrl, clock, 3.0)                                                # 벨트가 서기를 기다린 뒤 그 단계에서
        done = ctrl.pop_done()
        self.assertFalse(done[0]["ok"]); self.assertIn("KeyError", done[0]["reason"])
        self.assertFalse(any(c.startswith("M20") for c in ser.log))
        self.assertNotEqual(ctrl.arm_state()["state"], "Disconnected")
        ctrl.speed(40)                                                       # 라인이 다시 돌리면 돈다
        n = sum(c.startswith("M21") for c in ser.log); run(ctrl, clock, 0.5)
        self.assertGreater(sum(c.startswith("M21") for c in ser.log), n)
        self.assertIsNone(ctrl.submit({"id": "j", "op": "jog", "dx": 5.0}))

    def test_arm_state_shape(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2); ser.reject_next = "Error,A102,Soft limit:X"
        ctrl.submit({"id": "r", "op": "jog", "dx": 300.0}); run(ctrl, clock, 0.1)
        st = ctrl.arm_state()
        self.assertEqual(set(st), {"arm", "state", "ctrl_state", "pose", "joints", "d", "pump", "job", "halted",
                                   "roller_occupied", "log"})
        self.assertEqual(st["state"], "Run")
        self.assertEqual(st["job"], {"id": "r", "op": "jog", "step": 1, "steps": 1})
        self.assertEqual(st["log"], [[1, "Error,A102,Soft limit:X"]])
        self.assertAlmostEqual(st["pose"]["x"], 198.67, places=2)


    # ----- 마지막 리뷰 고침 -----

    def foreign(self, held=True):
        """남의 벨트(line2) 잡기 요청을 (시각, 라인, on)으로 모은다."""
        calls = []
        self.ctrl.request_hold = lambda line, holder, on: calls.append((self.clock(), line, on))
        self.ctrl.foreign_held = lambda line, holder: held
        self.ctrl.load_poses = lambda: POSES_FOREIGN
        return calls

    def long_move_in_flight(self, more=3.0):
        """아직 닿지 않았고 기한이 지금보다 more초 넘게 남은 팔 이동이 나간 때까지 민다. 그 기한을 돌려준다."""
        for _ in range(200):
            run(self.ctrl, self.clock, TICK)
            job = self.ctrl._job
            cur = job and job["cur"]
            if (cur and cur["kind"] == "motion" and cur["deadline"] - self.clock() > more
                    and abs(cur["target"]["x"] - self.ser.pose["x"]) > 1.0):
                return cur["deadline"]
        self.fail("긴 팔 이동이 나가지 않았다")

    def test_move_to_foreign_spot_stops_at_safe_height_without_hold(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        calls = self.foreign()
        run(ctrl, clock, 0.2)
        self.assertIsNone(ctrl.submit({"id": "m", "op": "move", "name": "poly_drop"}))
        run(ctrl, clock, 3.0)
        self.assertEqual(ctrl.pop_done(), [{"id": "m", "op": "move", "ok": True,
                                            "reason": "남의 벨트 위 자리라 안전 높이에서 멈춘다"}])
        self.assertEqual(calls, [])                              # 잡지 않았다
        self.assertEqual((ser.pose["x"], ser.pose["y"], ser.pose["z"]), (150.0, 120.0, 150.0))  # 자리 위 안전 높이에서 멈춘다

    def test_arm_reports_idle_while_belt_runs(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2); ctrl.speed(40); run(ctrl, clock, 1.0)
        st = ctrl.arm_state()
        self.assertEqual((st["state"], st["ctrl_state"]), ("Idle", "Run"))   # 벨트가 돌아도 팔은 서 있다
        self.assertIsNone(ctrl.submit({"id": "j", "op": "jog", "dx": 5.0})); run(ctrl, clock, 0.05)
        self.assertEqual(ctrl.arm_state()["state"], "Run")       # 작업 중
        run(ctrl, clock, 2.0)
        self.assertTrue(ctrl.pop_done()[0]["ok"])
        run(ctrl, clock, 0.4)
        self.assertEqual(ctrl.arm_state()["state"], "Idle")

    def test_arm_moving_without_job_is_run(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2); ctrl.speed(40); run(ctrl, clock, 1.0)
        with ctrl._lock:
            ctrl._wire.jog(5.0, 0.0, 0.0, 0.0, 2000)          # 작업 밖에서 나간 팔 이동
        for _ in range(40):
            run(ctrl, clock, TICK)
            if abs(ctrl.arm_state()["pose"]["x"] - 203.67) < 0.01:
                break
        self.assertEqual(ctrl.arm_state()["state"], "Run")       # 좌표가 막 바뀌었다
        run(ctrl, clock, 0.35)
        self.assertEqual(ctrl.arm_state()["state"], "Idle")

    def test_hold_reported_during_job(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2)
        self.assertIsNone(ctrl.submit({"id": "j", "op": "jog", "dz": -50.0})); run(ctrl, clock, 0.1)
        ser.freeze("Hold"); run(ctrl, clock, 0.1)
        st = ctrl.arm_state()
        self.assertEqual((st["state"], st["ctrl_state"]), ("Hold", "Hold"))
        self.assertIsNotNone(st["job"])                          # 작업 중이어도 Hold를 그대로 알린다

    def test_alarm_or_hold_mid_move_fails_at_once(self):
        for state in ("Hold", "Alarm"):
            clock = FakeClock(); ser = FakeSerial(clock)
            ctrl = CellController(ser, "line1", "arm1", lambda: self.cfg, lambda: POSES,
                                  lambda *a: CALIB, clock=clock)
            run(ctrl, clock, 0.2)
            self.assertIsNone(ctrl.submit({"id": "j", "op": "jog", "dz": -50.0})); run(ctrl, clock, 0.05)
            ser.freeze(state); run(ctrl, clock, 0.3)
            self.assertEqual(ctrl.pop_done(), [], state)          # 보낸 뒤 0.4초 전의 줄로는 끝내지 않는다
            run(ctrl, clock, 0.2)                                 # 기한(약 6.5초)까지 기다리지 않는다
            done = ctrl.pop_done()
            self.assertEqual(len(done), 1, state)
            self.assertFalse(done[0]["ok"]); self.assertIn(state, done[0]["reason"])

    def test_hold_mid_foreign_job_keeps_hold_until_resumed_and_still(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        calls = self.foreign()
        run(ctrl, clock, 0.2)
        self.assertIsNone(ctrl.submit(dict(PLACE_FOREIGN, id="h")))
        self.long_move_in_flight()
        ser.freeze("Hold"); run(ctrl, clock, 0.5)
        self.assertIn("Hold", ctrl.pop_done()[0]["reason"])
        t_fail = clock(); run(ctrl, clock, 3.0)
        self.assertFalse(any(not on for t, line, on in calls))   # Hold인 동안은 놓지 않는다
        self.assertGreaterEqual(sum(1 for t, line, on in calls if on and t > t_fail), 5)
        ser.freeze(None); t_resume = clock(); run(ctrl, clock, 3.0)
        releases = [t for t, line, on in calls if not on]
        self.assertEqual(len(releases), 1)
        self.assertGreaterEqual(releases[0], t_resume + 1.5 - 1e-6)

    def test_disconnect_keeps_foreign_hold_until_step_deadline(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        calls = self.foreign()
        run(ctrl, clock, 0.2)
        self.assertIsNone(ctrl.submit(dict(PLACE_FOREIGN, id="h")))
        deadline = self.long_move_in_flight()
        ser.fail = True; t_fail = clock() + TICK
        run(ctrl, clock, deadline - clock() + 1.0)
        self.assertEqual(ctrl.arm_state()["state"], "Disconnected")
        self.assertIn("포트", ctrl.pop_done()[0]["reason"])
        releases = [t for t, line, on in calls if not on]
        self.assertEqual(len(releases), 1)
        self.assertGreaterEqual(releases[0], deadline - 1e-6)
        self.assertLessEqual(releases[0], deadline + TICK + 1e-6)
        renew = [t for t, line, on in calls if on and t >= t_fail]
        self.assertGreaterEqual(len(renew), int((deadline - t_fail) / 0.5))   # 끊긴 뒤에도 0.5초마다 이었다
        self.assertEqual(calls[-1][2], False)                    # 놓은 뒤로는 요청하지 않는다

    def test_close_keeps_foreign_hold_at_most_three_seconds(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        calls = self.foreign()
        run(ctrl, clock, 0.2)
        self.assertIsNone(ctrl.submit(dict(PLACE_FOREIGN, id="h")))
        self.long_move_in_flight(more=3.5)
        t_close = clock(); n = len(ser.log)
        ctrl.close()
        releases = [t for t, line, on in calls if not on]
        self.assertEqual(len(releases), 1)
        self.assertAlmostEqual(releases[0], t_close + 3.0, places=6)
        self.assertGreaterEqual(sum(1 for t, line, on in calls if on and t >= t_close), 6)
        self.assertEqual(len(ser.log), n)                        # 닫는 동안 컨트롤러에는 보내지 않는다
        self.assertEqual(ctrl.pop_done()[-1]["reason"], "컨트롤러를 닫았다")

    def test_close_does_not_sleep_negative_when_request_overruns(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        calls = self.foreign()
        run(ctrl, clock, 0.2)
        self.assertIsNone(ctrl.submit(dict(PLACE_FOREIGN, id="h")))
        self.long_move_in_flight(more=3.5)

        def sleep(sec):
            if sec < 0:
                raise ValueError("sleep length must be non-negative")
            clock.advance(sec)
        ctrl.sleep = sleep
        slow = ctrl.request_hold

        def slow_request(line, holder, on):
            slow(line, holder, on)
            if on:
                clock.advance(10.0)                       # 요청이 기한을 넘겨 걸린다
        ctrl.request_hold = slow_request
        ctrl.close()                                      # ValueError 없이 끝난다
        self.assertEqual(calls[-1][2], False)             # 잡기는 풀었다

    def test_close_releases_at_short_in_flight_deadline(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        calls = self.foreign()
        run(ctrl, clock, 0.2)
        self.assertIsNone(ctrl.submit(dict(PLACE_FOREIGN, id="h")))
        self.long_move_in_flight()
        ctrl._job["cur"]["deadline"] = ctrl._motion_deadline = clock() + 1.0   # 기한이 1초 남은 이동
        t_close = clock(); ctrl.close()
        releases = [t for t, line, on in calls if not on]
        self.assertEqual(len(releases), 1)
        self.assertAlmostEqual(releases[0], t_close + 1.0, places=6)

    def test_close_without_foreign_hold_does_not_wait(self):
        ctrl, clock = self.ctrl, self.clock
        run(ctrl, clock, 0.2)
        ctrl.submit({"id": "j", "op": "jog", "dz": -50.0}); run(ctrl, clock, 0.1)
        t_close = clock(); ctrl.close()
        self.assertEqual(clock(), t_close)

    def test_home_job_succeeds(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2)
        self.assertIsNone(ctrl.submit({"id": "h", "op": "home"})); run(ctrl, clock, 2.0)
        self.assertIn("$H", ser.log)
        self.assertEqual(ctrl.pop_done(), [{"id": "h", "op": "home", "ok": True, "reason": ""}])

    def test_home_job_fails_on_alarm_or_hold(self):
        for state in ("Alarm", "Hold"):
            clock = FakeClock(); ser = FakeSerial(clock)
            ctrl = CellController(ser, "line1", "arm1", lambda: self.cfg, lambda: POSES,
                                  lambda *a: CALIB, clock=clock)
            if state == "Alarm":
                ser.freeze("Alarm")                               # $H를 받지 않고 Alarm 그대로다
            run(ctrl, clock, 0.2)
            self.assertIsNone(ctrl.submit({"id": "h", "op": "home"})); run(ctrl, clock, 0.1)
            if state == "Hold":
                ser.freeze("Hold")                                # 원점 복귀 중 일시 정지
            run(ctrl, clock, 0.5)
            done = ctrl.pop_done()
            self.assertEqual(len(done), 1, state)
            self.assertFalse(done[0]["ok"]); self.assertIn(state, done[0]["reason"])

    def test_home_job_times_out_after_60_seconds(self):
        ctrl, ser, clock = self.ctrl, self.ser, self.clock
        run(ctrl, clock, 0.2)
        self.assertIsNone(ctrl.submit({"id": "h", "op": "home"})); run(ctrl, clock, 0.1)
        ser.freeze("Home")                                        # 끝나지 않는 원점 복귀
        run(ctrl, clock, 59.0)
        self.assertEqual(ctrl.pop_done(), [])
        run(ctrl, clock, 1.5)
        done = ctrl.pop_done()
        self.assertFalse(done[0]["ok"]); self.assertIn("60초", done[0]["reason"])


if __name__ == "__main__":
    unittest.main()
