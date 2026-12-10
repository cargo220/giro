import json
import tempfile
import unittest
from pathlib import Path

import cell_state
from cell_core import CellController
from tests.fake_mirobot import FakeClock, FakeSerial
from tests.test_cell_core import run
from tests.test_cell_jobs import CALIB, S
from tests import temp_cell_state  # noqa: E402

setUpModule, tearDownModule = temp_cell_state()

POSE = {"x": 150.0, "y": 120.0, "z": 70.0, "a": 0.0, "b": 0.0, "c": 0.0}
POSES = {"pick_cyl": {"pose": dict(POSE, x=170.0)}, "roller": {"pose": dict(POSE, x=130.0, z=86.0)},
         "rework": {"pose": POSE}, "poly_drop": {"pose": dict(POSE, x=190.0), "belt": "line2"},
         "pick_4_tank": {"pose": dict(POSE, x=175.0, z=52.0)}}
TO_ROLLER = {"op": "pick_place", "pick": {"name": "pick_cyl"}, "place": {"name": "roller"}}
FROM_ROLLER = {"op": "pick_place", "pick": {"name": "roller"}, "place": {"name": "rework"}}
TO_BELT2 = {"op": "pick_place", "pick": {"name": "pick_4_tank"}, "place": {"name": "poly_drop"},
            "item": {"kind": "4_tank", "color": "RED", "look": "빨강 H 모양"}}


class StateFileTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.path = Path(self.tmp.name) / "state" / "cell_state.json"

    def tearDown(self):
        self.tmp.cleanup()

    def test_default_and_set(self):
        self.assertFalse(cell_state.load(self.path)["roller_occupied"])       # 파일이 없으면 처음 값
        cell_state.set_roller(True, "사람", self.path)
        data = json.loads(self.path.read_text(encoding="utf-8"))
        self.assertTrue(data["roller_occupied"])
        self.assertEqual(data["roller_by"], "사람")
        self.assertIn("있음", cell_state.describe(cell_state.load(self.path)))
        self.path.write_text("{깨짐", encoding="utf-8")
        self.assertFalse(cell_state.load(self.path)["roller_occupied"])       # 깨진 파일도 처음 값

    def test_queue_push_pop(self):
        self.assertEqual(cell_state.queue_items("line2", self.path), [])
        cell_state.queue_push("line2", {"kind": "4_tank", "color": "RED"}, "작업 a", self.path)
        cell_state.queue_push("line2", {"kind": "rear_blue", "color": "BLUE"}, "작업 b", self.path)
        items = cell_state.queue_items("line2", self.path)
        self.assertEqual([i["kind"] for i in items], ["4_tank", "rear_blue"])     # 놓은 순서대로
        self.assertEqual(items[0]["by"], "작업 a")
        self.assertIn("time", items[0])
        self.assertIn("line2 2개", cell_state.describe(cell_state.load(self.path)))
        self.assertEqual(cell_state.queue_pop("line2", self.path)["kind"], "4_tank")   # 맨 앞부터 꺼낸다
        self.assertEqual(len(cell_state.queue_items("line2", self.path)), 1)
        cell_state.set_roller(True, "사람", self.path)                              # 롤러 상태를 써도 줄은 남는다
        self.assertEqual(len(cell_state.queue_items("line2", self.path)), 1)
        self.assertEqual(cell_state.queue_clear("line2", self.path), 1)
        self.assertIsNone(cell_state.queue_pop("line2", self.path))
        self.assertEqual(cell_state.DEFAULTS["queues"], {})                         # 처음 값은 그대로

    def test_roller_rule(self):
        self.assertEqual(cell_state.roller_rule(TO_ROLLER, False), (None, True))
        self.assertIn("이미", cell_state.roller_rule(TO_ROLLER, True)[0])
        self.assertEqual(cell_state.roller_rule(FROM_ROLLER, True), (None, False))
        self.assertIn("없다", cell_state.roller_rule(FROM_ROLLER, False)[0])
        other = {"op": "pick_place", "pick": {"x": 1.0, "y": 2.0, "z": 3.0}, "place": {"name": "rework"}}
        self.assertEqual(cell_state.roller_rule(other, True), (None, None))


class ControllerRollerTest(unittest.TestCase):
    """작업 결과로 롤러 위 원기둥 상태가 바뀌고, 맞지 않는 작업은 받지 않는다."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.path = Path(self.tmp.name) / "cell_state.json"
        self.clock = FakeClock()
        self.ser = FakeSerial(self.clock)
        cfg = {"arms": {"arm2": dict(S)}}
        self.ctrl = CellController(self.ser, "line1", "arm2", lambda: cfg, lambda: POSES, lambda *a: CALIB,
                                   clock=self.clock, sleep=self.clock.advance, state_path=self.path)
        run(self.ctrl, self.clock, 0.2)

    def tearDown(self):
        self.tmp.cleanup()

    def occupied(self):
        return cell_state.load(self.path)["roller_occupied"]

    def test_place_then_pick(self):
        ctrl, clock = self.ctrl, self.clock
        self.assertIsNone(ctrl.submit(dict(TO_ROLLER, id="a")))
        self.assertFalse(self.occupied())                       # 끝나기 전에는 그대로
        run(ctrl, clock, 20.0)
        self.assertTrue(ctrl.pop_done()[0]["ok"])
        self.assertTrue(self.occupied())
        self.assertTrue(ctrl.arm_state()["roller_occupied"])
        self.assertIn("이미", ctrl.submit(dict(TO_ROLLER, id="b")))   # 하나 더 놓지 않는다
        self.assertIsNone(ctrl.submit(dict(FROM_ROLLER, id="c")))
        run(ctrl, clock, 20.0)
        self.assertTrue(ctrl.pop_done()[-1]["ok"])
        self.assertFalse(self.occupied())
        self.assertIn("없다", ctrl.submit(dict(FROM_ROLLER, id="d")))

    def test_belt2_place_is_recorded(self):
        ctrl, clock = self.ctrl, self.clock
        ctrl.request_hold = lambda line, holder, on: None          # line2 벨트는 잡혔다고 본다
        ctrl.foreign_held = lambda line, holder: True
        self.assertIsNone(ctrl.submit(dict(TO_BELT2, id="p1")))
        self.assertEqual(cell_state.queue_items("line2", self.path), [])            # 끝나기 전에는 없다
        run(ctrl, clock, 20.0)
        self.assertTrue(ctrl.pop_done()[-1]["ok"])
        items = cell_state.queue_items("line2", self.path)
        self.assertEqual(len(items), 1)
        self.assertEqual((items[0]["kind"], items[0]["color"], items[0]["place"]), ("4_tank", "RED", "poly_drop"))
        self.assertEqual(items[0]["pick"], "pick_4_tank")
        # 자기 벨트 자리(rework)에 놓으면 적지 않는다
        self.assertIsNone(ctrl.submit({"op": "pick_place", "pick": {"name": "pick_4_tank"},
                                       "place": {"name": "rework"}, "id": "p2"}))
        run(ctrl, clock, 20.0)
        self.assertEqual(len(cell_state.queue_items("line2", self.path)), 1)

    def test_stopped_job_keeps_state(self):
        ctrl, clock = self.ctrl, self.clock
        self.assertIsNone(ctrl.submit(dict(TO_ROLLER, id="a")))
        run(ctrl, clock, 0.5)
        ctrl.submit({"id": "s", "op": "stop"})
        run(ctrl, clock, 5.0)
        done = [d for d in ctrl.pop_done() if d["id"] == "a"][0]
        self.assertFalse(done["ok"])
        self.assertIn("roller_occupied", done["reason"])         # 사람이 보고 고치라고 알린다
        self.assertFalse(self.occupied())


if __name__ == "__main__":
    unittest.main()
