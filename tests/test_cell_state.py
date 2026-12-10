import json
import tempfile
import unittest
from pathlib import Path

import cell_state
from cell_core import CellController
from tests.fake_mirobot import FakeClock, FakeSerial
from tests.test_cell_core import run
from tests.test_cell_jobs import CALIB, S

POSE = {"x": 150.0, "y": 120.0, "z": 70.0, "a": 0.0, "b": 0.0, "c": 0.0}
POSES = {"pick_cyl": {"pose": dict(POSE, x=170.0)}, "roller": {"pose": dict(POSE, x=130.0, z=86.0)},
         "rework": {"pose": POSE}}
TO_ROLLER = {"op": "pick_place", "pick": {"name": "pick_cyl"}, "place": {"name": "roller"}}
FROM_ROLLER = {"op": "pick_place", "pick": {"name": "roller"}, "place": {"name": "rework"}}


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
