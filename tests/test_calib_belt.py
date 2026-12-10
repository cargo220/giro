import json
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import arm_calib as ac
import calib_arm as ca
import mirobot as mb
from tests.fake_mirobot import FakeClock, FakeSerial

# 가짜 셀: 벨트 +1 mm에 부품이 팔 좌표로 BELT 만큼 움직이고, 카메라는 팔 (x, y)를 아래 식으로 본다.
BELT = (0.6, -0.8)            # 벨트 D 1 mm에 부품이 팔 좌표로 움직이는 양(길이 1). 벨트가 팔 축과 비스듬하다
PX_PER_MM = 1.9


def to_pixel(x, y):
    # 카메라가 팔 좌표계에서 90° 돌아 있고 1.9 px/mm다
    return 160 + PX_PER_MM * (y + 180.0), 120 + PX_PER_MM * (x - 150.0)


class Term:
    def __init__(self):
        self.said = []

    def say(self, msg):
        self.said.append(msg)

    def show(self, text):
        pass


class FakeArm:
    name = "arm2"
    label = "가짜"

    def __init__(self):
        self.belts = []

    def belt(self, mm):
        self.belts.append(mm)


class World:
    """부품 하나가 벨트 위에 있다. 사람이 부품을 손으로 옮기면 place()로 놓는다."""

    def __init__(self):
        self.d = 0.0
        self.part = (150.0, -180.0)
        self.part_d = 0.0
        self.arm_over_part = False
        self.jitter = None   # (u, v)에 더할 값. 가장자리에 걸린 척할 때 쓴다

    def place(self, x, y):
        self.part, self.part_d = (x, y), self.d

    def part_xy(self):
        dd = self.d - self.part_d
        return self.part[0] + dd * BELT[0], self.part[1] + dd * BELT[1]

    def stable(self):
        if self.arm_over_part:
            return "블럭이 0개 보인다. 측정 범위 안에 하나만 둔다"
        u, v = to_pixel(*self.part_xy())
        if self.jitter:
            u, v = u + self.jitter[0], v + self.jitter[1]
        return "OBJ", int(round(u)), int(round(v))

    def latest(self):
        got = self.stable()
        return [] if isinstance(got, str) else [got]


class BeltHarness(unittest.TestCase):
    """가짜 셀과 보정 도구를 만들고, 사람이 하는 일(컵 대기, 키)을 흉내 내는 도우미. 시험은 아래 클래스에 있다."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.world = World()
        self.term = Term()
        self.arm = FakeArm()
        cfg = {"arms": {"arm2": {}}, "feed_mm_min": 2000, "safe_z_mm": 150.0, "z_min_mm": None}
        path = Path(self.tmp.name) / "calib-arm2-cam1-cyl.json"
        self.tele = ca.Calib(cfg, {"arm2": self.arm}, "arm2", self.term, self.world, path, "cam1", [], "cyl")
        self.tele.roi = (0, 0, 320, 240)
        self.set_status(pose=(100.0, -100.0, 120.0))
        self.now = 1000.0

    def tearDown(self):
        self.tmp.cleanup()

    def set_status(self, pose=None, state="Idle"):
        old = self.tele.status["pose"] if self.tele.status else None
        x, y, z = pose if pose is not None else (old["x"], old["y"], old["z"])
        self.tele.status = {"state": state, "d": self.world.d, "pump": 0, "joints": {},
                            "pose": {"x": x, "y": y, "z": z, "a": 0.0, "b": 0.0, "c": 0.0}}

    def teach_here(self, err=(0.0, 0.0)):
        """사람이 컵을 부품 가운데에 대고(n) 팔을 치운 뒤 m을 누른다."""
        x, y = self.world.part_xy()
        self.set_status(pose=(x + err[0], y + err[1], 84.9))
        self.tele.busy_until = 0.0                         # 앞서 보낸 이동의 대기 시간이 남아 있지 않게
        self.world.arm_over_part = True
        self.tele.on_key("n")
        self.world.arm_over_part = False
        self.set_status(pose=(100.0, -100.0, 150.0))
        self.tele.on_key("m")

    def finish_belt(self):
        """보낸 벨트 칸을 실행하고, 다음 tick들이 멈춤과 다시 보기를 처리하게 한다."""
        mm = self.arm.belts[-1]
        self.world.d += mm
        self.set_status()
        self.tele.busy_until = 0.0
        self.now += 1.0
        self.tele.tick(self.now)                          # 섰다 → settle
        self.now += ca.BELT_SETTLE_SEC + ca.STABLE_SEC + 0.01
        self.tele.tick(self.now)                          # 부품을 다시 본다

    def measure_direction(self, key="."):
        self.tele.on_key("v")
        self.tele.on_key(key)
        self.tele.on_key("y")
        self.assertEqual(self.arm.belts[-1], ca.BELT_DIR_MM * (1 if key == "." else -1))
        self.finish_belt()
        self.assertEqual(self.tele.belt_run["phase"], "teach")
        x, y = self.world.part_xy()                        # 사람이 컵을 다시 댄다(팔 좌표만 잡음)
        self.set_status(pose=(x, y, 84.9))
        self.tele.on_key("m")
        self.assertIsNone(self.tele.belt_run)

    def sweep(self, key="."):
        self.tele.on_key("v")
        self.tele.on_key(key)
        self.tele.on_key("y")
        for _ in range(50):
            if self.tele.belt_run is None:
                break
            self.finish_belt()


class BeltCalibTest(BeltHarness):
    def test_full_flow_two_lines(self):
        self.tele.roi = None                               # 범위 끝에서 멈추지 않게 해 한 줄을 끝까지 훑는다
        self.teach_here()
        self.assertEqual(self.tele.points[-1]["source"], "manual")
        self.assertEqual(self.tele.points[-1]["d"], 0.0)
        self.measure_direction()
        vec = ca.belt_vector(self.tele.points)
        self.assertAlmostEqual(vec[0], BELT[0], places=6)
        self.assertAlmostEqual(vec[1], BELT[1], places=6)
        self.world.arm_over_part = False
        self.sweep()
        belt_pts = [p for p in self.tele.points if p["source"] == "belt"]
        self.assertEqual(len(belt_pts), int(ca.BELT_MAX_MM // ca.BELT_STEP_MM))
        self.assertIn("줄 끝", self.term.said[-1])
        for p in belt_pts:                                 # 계산한 팔 좌표가 실제 부품 자리와 같다
            dd = p["d"] - p["belt_from"]["d"]
            self.assertAlmostEqual(p["x"], 150.0 + (p["d"]) * BELT[0], places=6)
            self.assertAlmostEqual(p["y"], -180.0 + (p["d"]) * BELT[1], places=6)
            self.assertEqual(p["z"], 84.9)
            self.assertGreater(abs(dd), 0)
        # 부품을 벨트 반대쪽 가장자리로 옮겨 두 번째 줄
        self.world.place(170.0, -175.0)
        self.teach_here()
        self.sweep(",")
        f = ac.summarize(self.tele.points)
        self.assertIsNotNone(f)
        self.assertLess(f["loo_max_mm"], 0.6)              # 픽셀을 정수로 반올림한 만큼만 어긋난다
        saved = json.loads(self.tele.path.read_text(encoding="utf-8"))
        self.assertEqual(len(saved["points"]), len(self.tele.points))
        self.assertEqual(sorted({p["source"] for p in saved["points"]}), ["belt", "belt-dir", "manual"])

    def test_refuses_when_belt_moved_after_last_point(self):
        self.teach_here()
        self.world.d += 10.0
        self.set_status()
        self.tele.on_key("v")
        self.assertIsNone(self.tele.belt_run)
        self.assertIn("벨트가 움직였다", self.term.said[-1])

    def test_refuses_when_arm_still_over_part(self):
        self.teach_here()
        self.world.arm_over_part = True
        self.tele.on_key("v")
        self.assertIsNone(self.tele.belt_run)
        self.assertIn("0개", self.term.said[-1])

    def test_refuses_when_part_was_pushed(self):
        self.teach_here()
        self.world.place(150.0, -170.0)                    # 사람이 부품을 건드렸다
        self.tele.on_key("v")
        self.assertIsNone(self.tele.belt_run)
        self.assertIn("다르다", self.term.said[-1])

    def test_belt_did_not_move(self):
        self.teach_here()
        self.tele.on_key("v")
        self.tele.on_key(".")
        self.tele.on_key("y")
        self.set_status()                                  # D가 그대로인 채 Idle
        self.tele.busy_until = 0.0
        self.tele.tick(self.now + 1)
        self.assertIsNone(self.tele.belt_run)
        self.assertIn("D가", self.term.said[-1])

    def test_key_stops_and_e_cancels_direction(self):
        self.teach_here()
        self.tele.on_key("v")
        self.tele.on_key(".")
        self.tele.on_key("y")
        self.tele.on_key("x")                              # 옮기는 중 아무 키
        self.assertIsNone(self.tele.belt_run)
        self.assertIn("멈춤", self.term.said[-1])
        # 방향 재기 중 e로 그만두면 자동으로 잡은 픽셀도 버린다
        self.world.d += ca.BELT_DIR_MM
        self.set_status()
        self.teach_here()
        self.tele.on_key("v")
        self.tele.on_key(".")
        self.tele.on_key("y")
        self.finish_belt()
        self.assertEqual(self.tele.belt_run["phase"], "teach")
        self.tele.on_key("e")
        self.assertIsNone(self.tele.belt_run)
        self.assertIsNone(self.tele.pixel)

    def test_belt_jog_keys_still_work(self):
        # 벨트 훑기 상태 이름이 조종 도구의 벨트 키(, .) 처리를 가리지 않는다
        self.tele.on_key(",")
        self.assertEqual(self.arm.belts, [-10.0])

    def test_other_key_cancels_choice(self):
        self.teach_here()
        self.tele.on_key("v")
        self.tele.on_key("w")
        self.assertIsNone(self.tele.belt_run)
        self.assertEqual(self.arm.belts, [])

    def test_off_line_point_is_dropped(self):
        self.teach_here()
        self.measure_direction()
        self.tele.on_key("v")
        self.tele.on_key(".")
        self.tele.on_key("y")
        self.finish_belt()
        self.finish_belt()
        before = len(self.tele.points)
        self.world.jitter = (6, 0)                         # 가장자리에 걸려 가운데가 틀어졌다
        self.finish_belt()
        self.assertIsNone(self.tele.belt_run)
        self.assertEqual(len(self.tele.points), before)
        self.assertIn("직선", self.term.said[-1])

    def test_stops_before_roi_edge(self):
        self.tele.roi = (0, 0, 320, 215)
        self.teach_here()
        self.measure_direction()
        self.sweep()
        self.assertIn("측정 범위 끝", self.term.said[-1])
        last = self.tele.points[-1]
        self.assertLessEqual(last["v"], 215 - ca.BELT_EDGE_PX)
        self.assertGreater(len([p for p in self.tele.points if p["source"] == "belt"]), 1)


class CenterPickTest(BeltHarness):
    """벨트 중앙 집기: 벨트 방향을 잰 놓임이 중앙선이 되고, 집을 때 옆 위치를 그 선 위로 옮긴다."""

    def calibrate(self):
        self.tele.roi = None
        self.teach_here()                                   # 벨트 가운데에 둔 원기둥(150, -180)
        self.measure_direction()
        self.sweep()
        self.world.place(160.0, -150.0)                     # 옆으로 10 mm 옮긴 둘째 줄
        self.teach_here()
        self.sweep(",")
        return ac.summarize(self.tele.points)

    def test_center_line_is_first_placement(self):
        f = self.calibrate()
        line = f["center_line"]
        self.assertAlmostEqual(line["x"], 150.0, places=3)
        self.assertAlmostEqual(line["y"], -180.0, places=3)
        n = (BELT[0] ** 2 + BELT[1] ** 2) ** 0.5
        self.assertAlmostEqual(line["dx"], BELT[0] / n, places=5)
        self.assertAlmostEqual(line["dy"], BELT[1] / n, places=5)

    def test_o_snaps_to_center_line_and_refuses_far(self):
        self.calibrate()
        self.tele.center_tol = 5.0
        self.world.d += 0.0
        # 중앙선에서 옆으로 3 mm 비킨 원기둥: 벨트 방향 위치는 따라가고 옆은 중앙선 위로
        n = (BELT[0] ** 2 + BELT[1] ** 2) ** 0.5
        ux, uy = BELT[0] / n, BELT[1] / n
        along = 20.0
        cx, cy = 150.0 + along * ux, -180.0 + along * uy
        self.world.place(cx - 3.0 * uy, cy + 3.0 * ux)
        self.set_status(pose=(100.0, -100.0, 150.0))
        self.tele.busy_until = 0.0
        self.tele.on_key("o")
        self.assertIsNotNone(self.tele.move_to)
        self.assertAlmostEqual(self.tele.move_to["x"], cx, delta=0.8)
        self.assertAlmostEqual(self.tele.move_to["y"], cy, delta=0.8)
        self.assertIn("중앙선", self.term.said[-1])
        self.tele.on_key("n")                               # y가 아니면 가지 않는다
        # 8 mm 비키면 집지 않는다
        self.world.place(cx - 8.0 * uy, cy + 8.0 * ux)
        self.tele.on_key("o")
        self.assertIsNone(self.tele.move_to)
        self.assertIn("벗어났다", self.term.said[-1])

    def test_without_center_follows_part(self):
        self.calibrate()
        n = (BELT[0] ** 2 + BELT[1] ** 2) ** 0.5
        ux, uy = BELT[0] / n, BELT[1] / n
        px, py = 150.0 + 20.0 * ux - 3.0 * uy, -180.0 + 20.0 * uy + 3.0 * ux
        self.world.place(px, py)
        self.set_status(pose=(100.0, -100.0, 150.0))
        self.tele.busy_until = 0.0
        self.tele.on_key("o")
        self.assertAlmostEqual(self.tele.move_to["x"], px, delta=0.8)
        self.assertAlmostEqual(self.tele.move_to["y"], py, delta=0.8)


class SerialIntegrationTest(unittest.TestCase):
    """실물과 같은 명령 줄·상태 줄을 쓰는 가짜 컨트롤러로 한 줄을 훑는다. 시간은 가짜 시계가 흘린다."""

    def test_sweep_through_fake_controller(self):
        clock = FakeClock()
        ser = FakeSerial(clock)
        arm = mb.Arm(mb.Controller(ser), "arm2", None)
        start = (150.0, -180.0)
        state = {"over": False}

        class Cam:
            def part(self):
                return start[0] + ser.d * BELT[0], start[1] + ser.d * BELT[1]

            def stable(self):
                if state["over"]:
                    return "블럭이 0개 보인다"
                u, v = to_pixel(*self.part())
                return "OBJ", int(round(u)), int(round(v))

            def latest(self):
                got = self.stable()
                return [] if isinstance(got, str) else [got]

        cam = Cam()
        cfg = {"arms": {"arm2": {}}, "feed_mm_min": 2000, "safe_z_mm": 150.0, "z_min_mm": None}
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        term = Term()
        with mock.patch("time.time", clock), mock.patch("arm_teleop.mb.load_config", return_value=cfg):
            tele = ca.Calib(cfg, {"arm2": arm}, "arm2", term, cam, Path(tmp.name) / "c.json", "cam1", [], "")
            tele.roi = None

            def run(sec):
                for i in range(int(sec / 0.05)):
                    clock.advance(0.05)
                    if i % 4 == 0:
                        tele.poll()
                    tele.tick(clock())

            def touch_part():
                x, y = cam.part()
                ser.pose.update(x=x, y=y, z=84.9)
                run(0.6)

            touch_part()
            state["over"] = True
            tele.on_key("n")
            state["over"] = False
            ser.pose.update(x=100.0, y=-100.0, z=150.0)
            run(0.6)
            tele.on_key("m")
            self.assertEqual(len(tele.points), 1)
            for key in "v.y":
                tele.on_key(key)
            run(5.0)
            self.assertIn("M21 G91 G01 D30.00 F%d" % mb.EXBOX_MOVE_FEED, ser.log)
            self.assertEqual(tele.belt_run["phase"], "teach")
            touch_part()
            tele.on_key("m")
            self.assertEqual(tele.points[-1]["source"], "belt-dir")
            ser.pose.update(x=100.0, y=-100.0, z=150.0)
            run(0.6)
            for key in "v.y":
                tele.on_key(key)
            run(40.0)
        self.assertIsNone(tele.belt_run)
        self.assertIn("줄 끝", term.said[-1])
        belt_pts = [p for p in tele.points if p["source"] == "belt"]
        self.assertEqual(len(belt_pts), int(ca.BELT_MAX_MM // ca.BELT_STEP_MM))
        self.assertAlmostEqual(ser.d, ca.BELT_DIR_MM + ca.BELT_MAX_MM, places=6)
        for p in belt_pts:
            self.assertAlmostEqual(p["x"], start[0] + p["d"] * BELT[0], places=2)
            self.assertAlmostEqual(p["y"], start[1] + p["d"] * BELT[1], places=2)


class HelperTest(unittest.TestCase):
    LINE_CALIB = {"fit": {"model": "similarity", "matrix": [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
                          "center_line": {"x": 0.0, "y": 0.0, "dx": 1.0, "dy": 0.0}},
                  "center_tol_mm": 5.0}

    def test_pick_xy_snaps_and_refuses(self):
        x, y, side = ac.pick_xy(self.LINE_CALIB, 40.0, 3.0)
        self.assertEqual((x, y), (40.0, 0.0))
        self.assertAlmostEqual(side, 3.0)
        with self.assertRaises(ValueError) as ctx:
            ac.pick_xy(self.LINE_CALIB, 40.0, -6.0)
        self.assertIn("6.0 mm", str(ctx.exception))
        plain = {"fit": self.LINE_CALIB["fit"]}
        self.assertEqual(ac.pick_xy(plain, 40.0, 3.0), (40.0, 3.0, None))
        no_line = {"fit": {"matrix": [[1, 0, 0], [0, 1, 0], [0, 0, 1]], "center_line": None}, "center_tol_mm": 5.0}
        with self.assertRaises(ValueError):
            ac.pick_xy(no_line, 1.0, 1.0)

    def test_save_keeps_center_tol(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "c.json"
            ac.save(path, "arm2", "cam1", [], "cyl", 5.0)
            self.assertEqual(json.loads(path.read_text(encoding="utf-8"))["center_tol_mm"], 5.0)
            ac.save(path, "arm2", "cam1", [], "cyl")
            self.assertNotIn("center_tol_mm", json.loads(path.read_text(encoding="utf-8")))

    def test_arm_cmd_pick_spec_uses_center(self):
        import arm_cmd
        notes = []
        spec = arm_cmd.pick_spec("물건", {}, [("OBJ", 40, 3)], self.LINE_CALIB, 85.0, "line1", notes)
        self.assertEqual((spec["x"], spec["y"], spec["z"]), (40.0, 0.0, 85.0))
        self.assertIn("중앙선", notes[0])
        with self.assertRaises(ValueError):
            arm_cmd.pick_spec("물건", {}, [("OBJ", 40, 9)], self.LINE_CALIB, 85.0, "line1")

    def test_line_predict(self):
        seen = [(0.0, 100.0, 50.0), (10.0, 100.0, 69.0), (20.0, 100.0, 88.0)]
        u, v = ca.line_predict(seen, 30.0)
        self.assertAlmostEqual(u, 100.0)
        self.assertAlmostEqual(v, 107.0)
        self.assertIsNone(ca.line_predict(seen[:1], 5.0))

    def test_belt_vector_needs_direction_point(self):
        pts = [{"x": 1.0, "y": 2.0, "d": 0.0, "source": "manual"}]
        self.assertIsNone(ca.belt_vector(pts))
        # 컵으로 잰 거리가 벨트 30 mm에 34.5 mm(1.15배)여도, 계산에는 방향만 쓰고 거리는 D 1 = 1 mm다
        pts.append({"x": 1.0 + 30 * 0.69, "y": 2.0 - 30 * 0.92, "d": 30.0, "source": "belt-dir",
                    "belt_from": {"x": 1.0, "y": 2.0, "z": 80.0, "d": 0.0}})
        mx, my = ac.measured_belt_vector(pts)
        self.assertAlmostEqual(mx, 0.69)
        self.assertAlmostEqual(my, -0.92)
        vx, vy = ca.belt_vector(pts)
        self.assertAlmostEqual(vx, 0.6)
        self.assertAlmostEqual(vy, -0.8)

    def test_refresh_belt_points(self):
        ref = {"x": 0.0, "y": 0.0, "z": 80.0, "d": 0.0}
        pts = [dict(ref, u=100, v=100, source="manual"),
               {"x": 0.0, "y": -23.0, "z": 80.0, "d": 20.0, "u": 100, "v": 126, "source": "belt-dir", "belt_from": ref},
               {"x": 0.0, "y": -28.75, "z": 80.0, "d": 25.0, "u": 100, "v": 133, "source": "belt", "belt_from": ref}]
        self.assertEqual(ac.refresh_belt_points(pts), 1)       # 예전 계산(1.15배)으로 넣은 벨트 점을 고친다
        self.assertAlmostEqual(pts[2]["y"], -25.0)
        self.assertEqual(pts[1]["y"], -23.0)                  # 사람이 잡은 점은 그대로 둔다
        self.assertEqual(ac.refresh_belt_points(pts), 0)

    def test_collinear_points_use_similarity(self):
        # 한 줄(u가 거의 같다)에 원근이 조금 있는 점들: 아핀·호모그래피가 한 점 뺀 오차로 이겨도 쓰지 않는다
        pts = []
        for k in range(8):
            v = 140 + 9 * k
            pts.append({"u": 194 + k % 2, "v": v, "x": 22.7 + (v - 140) * 0.78 * (1 + 0.002 * (v - 140)),
                        "y": -195.0, "z": 76.6})
        f = ac.summarize(pts)
        self.assertEqual(f["model"], "similarity")
        self.assertLess(f["spread_px"], ac.MIN_SPREAD_PX)
        # 두 줄을 20 mm(약 26 px) 벌리면 다른 방식도 고를 수 있다
        wide = pts + [dict(p, u=p["u"] + 26, y=p["y"] + 20.0) for p in pts]
        self.assertGreaterEqual(ac.summarize(wide)["spread_px"], ac.MIN_SPREAD_PX)

    def test_board_roi(self):
        self.assertEqual(ca.board_roi(ca.BOARD_SCRIPTS["block"]), (118, 66, 142, 136))
        self.assertEqual(ca.board_roi(ca.BOARD_SCRIPTS["obj"]), (95, 152, 182, 83))


if __name__ == "__main__":
    unittest.main()
