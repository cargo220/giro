import json
import threading
import time
import unittest
from unittest import mock
import uuid

try:
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import Bool, Float32, Int32, String
    HAVE_ROS = True
except ImportError:
    HAVE_ROS = False

from cell_core import CellController
from tests.fake_mirobot import FakeSerial
from tests.test_cell_jobs import CALIB, POSES, S
from tests import temp_cell_state  # noqa: E402

setUpModule, tearDownModule = temp_cell_state()

POSES_NODE = dict(POSES, poly_drop={"pose": dict(POSES["rework"]["pose"], x=170.0), "belt": "line2"})


class RealClock:
    """FakeSerial이 시계 자리에 받는 모양(now, 호출, _listeners)을 실제 시간으로 채운다."""

    def __init__(self):
        self._listeners = []

    def now(self):
        return time.time()

    def __call__(self):
        return time.time()


class RecSerial(FakeSerial):
    """줄마다 보낸 시각을 남기고, ?마다 (시각, D)를 남긴다."""

    def __init__(self, clock):
        super().__init__(clock)
        self.times = []
        self.samples = []

    def _command(self, line):
        now = time.time()
        self.times.append(now)
        if line == "?":
            self.samples.append((now, self.d))
        super()._command(line)


def wait(cond, timeout=5.0):
    end = time.time() + timeout
    while time.time() < end:
        value = cond()
        if value:
            return value
        time.sleep(0.02)
    raise AssertionError("시간 안에 조건이 맞지 않았다")


@unittest.skipUnless(HAVE_ROS, "rclpy를 불러올 수 없다")
class CellNodeTest(unittest.TestCase):
    two_nodes = False

    def setUp(self):
        import cell_node
        self.ctx = Context()
        rclpy.init(context=self.ctx)
        clock = RealClock()
        self.ser1, self.ser2 = RecSerial(clock), RecSerial(clock)
        cfg = {"arms": {"arm1": dict(S)}}
        self.ctrl1 = CellController(self.ser1, "line1", "arm1", lambda: cfg,
                                    lambda: POSES_NODE, lambda part: CALIB)
        self.ctrl2 = CellController(self.ser2, "line2", None, lambda: cfg,
                                    lambda: POSES_NODE, lambda part: CALIB)
        tag = uuid.uuid4().hex[:8]
        self.node1 = cell_node.CellNode(self.ctrl1, "arm1", context=self.ctx)
        self.node2 = cell_node.CellNode(self.ctrl2, None, namespace="line2", context=self.ctx)
        self.probe = rclpy.create_node("probe_" + tag, context=self.ctx)
        self.got = {}
        self.pubs = {}
        for name, typ in (("/arm1/done", String), ("/arm1/state", String), ("conveyor/moving", Bool),
                          ("conveyor/position", Float32)):
            self.probe.create_subscription(typ, name, self._store(name), 10)
        self.executor = SingleThreadedExecutor(context=self.ctx)
        for n in (self.node1, self.node2, self.probe):
            self.executor.add_node(n)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        # 발견이 끝나 발행이 닿을 때까지 기다린다.
        wait(lambda: self.node1.done_pub.get_subscription_count() >= 1)
        wait(lambda: self.node1.hold_pub.get_subscription_count() >= 2)
        wait(lambda: self.node2.hold_pub.get_subscription_count() >= 2)
        self.ctrl1.start()
        self.ctrl2.start()

    def tearDown(self):
        self.executor.shutdown()
        self.thread.join(timeout=3.0)
        self.node1.shutdown()
        self.node2.shutdown()
        for n in (self.node1, self.node2, self.probe):
            n.destroy_node()
        rclpy.shutdown(context=self.ctx)

    def _store(self, name):
        def fn(msg):
            self.got.setdefault(name, []).append((time.time(), msg.data))
        return fn

    def pub(self, topic, typ, data):
        key = (topic, typ)
        if key not in self.pubs:
            self.pubs[key] = self.probe.create_publisher(typ, topic, 10)
        pub = self.pubs[key]
        wait(lambda: pub.get_subscription_count() >= 1)
        pub.publish(typ(data=data))

    def json_for(self, topic, pred, since=0.0, timeout=5.0):
        def find():
            for t, data in list(self.got.get(topic, [])):
                if t < since:
                    continue
                d = json.loads(data)
                if pred(d):
                    return d
            return None
        return wait(find, timeout)

    def test_cmd_done_and_state_round_trip(self):
        t0 = time.time()
        self.pub("/arm1/cmd", String, '{"id": "j1", "op": "jog", "dx": 5.0}')
        done = self.json_for("/arm1/done", lambda d: d["id"] == "j1", t0)
        self.assertTrue(done["ok"])
        state = self.json_for("/arm1/state", lambda s: s["job"] is None and s["pose"]
                              and abs(s["pose"]["x"] - 203.67) < 0.01, t0)
        self.assertAlmostEqual(state["pose"]["x"], 198.67 + 5.0, places=1)

    def test_line_busy_while_job_or_hold(self):
        # 자동 라인에 "팔 작업 중"을 알리는 값: 이 컨트롤러 팔의 작업이나 다른 팔의 벨트 잡기
        self.assertFalse(self.node2.line_busy())
        self.ctrl2.hold("arm1")
        self.assertTrue(self.node2.line_busy())
        self.ctrl2.release("arm1")
        self.assertFalse(self.node2.line_busy())
        with mock.patch.object(self.ctrl1, "arm_state", return_value={"job": {"id": "x", "op": "pick_place"}}):
            self.assertTrue(self.node1.line_busy())
        with mock.patch.object(self.ctrl1, "arm_state", return_value={"job": None}):
            self.assertFalse(self.node1.line_busy())

    def test_bad_json_reports_format(self):
        t0 = time.time()
        self.pub("/arm1/cmd", String, "not json")
        self.assertEqual(self.json_for("/arm1/done", lambda d: True, t0)["reason"], "명령 형식")
        self.pub("/arm1/cmd", String, '{"op": "jog"}')
        self.assertEqual(self.json_for("/arm1/done", lambda d: d["reason"] == "명령 형식" and d["op"] is None,
                                       t0)["ok"], False)

    def test_belt_topics_unchanged(self):
        self.pub("conveyor/move", Float32, -10.0)
        wait(lambda: any(d for _, d in self.got.get("conveyor/moving", []) if d))
        wait(lambda: any(abs(p + 10.0) < 0.1 for _, p in self.got.get("conveyor/position", [])))

    def test_move_to_other_controllers_belt_spot_stops_at_safe_height(self):
        self.pub("/line2/conveyor/speed", Int32, 40)
        wait(lambda: self.ser2.d > 2.0)
        t0 = time.time()
        self.pub("/arm1/cmd", String, '{"id": "m", "op": "move", "name": "poly_drop"}')
        done = self.json_for("/arm1/done", lambda d: d["id"] == "m", t0)
        self.assertTrue(done["ok"], done)
        self.assertEqual(done["reason"], "남의 벨트 위 자리라 안전 높이에서 멈춘다")
        self.assertEqual((self.ser1.pose["x"], self.ser1.pose["z"]), (170.0, 150.0))   # 자리 위 안전 높이
        self.assertEqual(self.ctrl2.hold_state()["held_by"], [])                     # 잡지 않았다
        d = self.ser2.d
        time.sleep(0.5)
        self.assertGreater(self.ser2.d, d)                                           # line2 벨트는 계속 돈다

    def test_foreign_held_trusts_only_state_after_request(self):
        node = self.node1
        held = String(data=json.dumps({"line": "line9", "held_by": ["arm1"], "stopped": True}))
        node.on_hold_state(held)
        node.request_hold("line9", "arm1", True)
        self.assertFalse(node.foreign_held("line9", "arm1"))     # 요청 전에 받은 상태는 믿지 않는다
        time.sleep(0.01)
        node.on_hold_state(held)
        self.assertTrue(node.foreign_held("line9", "arm1"))
        node.request_hold("line9", "arm1", True)                 # 같은 잡기를 다시 요청해도 처음 시각을 둔다
        self.assertTrue(node.foreign_held("line9", "arm1"))
        node.request_hold("line9", "arm1", False)
        self.assertFalse(node.foreign_held("line9", "arm1"))     # 놓으면 믿지 않는다
        node.request_hold("line9", "arm1", True)
        self.assertFalse(node.foreign_held("line9", "arm1"))     # 새 잡기는 그 뒤에 받은 상태만 믿는다

    def test_place_on_other_controllers_belt_stops_it_while_placing(self):
        self.pub("/line2/conveyor/speed", Int32, 40)
        wait(lambda: self.ser2.d > 2.0)
        t0 = time.time()
        self.pub("/arm1/cmd", String, json.dumps({"id": "p", "op": "pick_place", "pick": {"name": "rework"},
                                                  "place": {"name": "poly_drop"}}))
        idx = wait(lambda: next((i for i, c in enumerate(self.ser1.log) if c.startswith("M20 G90")), None) is not None
                   and next(i for i, c in enumerate(self.ser1.log) if c.startswith("M20 G90")) + 1) - 1
        moved_at = self.ser1.times[idx]
        d_at_move = [d for t, d in self.ser2.samples if t <= moved_at][-1]
        time.sleep(0.5)
        # 2026-12-16: 남의 벨트 위에 놓기만 하면 놓는 자리 위에 올 때까지는 그 벨트를 세우지 않는다
        self.assertGreater(self.ser2.d, d_at_move)
        done = self.json_for("/arm1/done", lambda d: d["id"] == "p", t0, timeout=20.0)
        self.assertTrue(done["ok"], done)
        blow = next(i for i, c in enumerate(self.ser1.log) if c == "M3 S500")
        t_blow = self.ser1.times[blow]
        ds = [d for t, d in self.ser2.samples if t_blow - 0.3 <= t <= t_blow + 0.3]
        self.assertTrue(ds)
        self.assertAlmostEqual(max(ds), min(ds), places=2)              # 불어서 놓는 동안에는 서 있다
        self.assertEqual((self.ser1.pose["x"], self.ser1.pose["z"]), (170.0, 150.0))   # 놓고 안전 높이로 올라왔다
        d_done = self.ser2.d
        time.sleep(1.0)
        self.assertGreater(self.ser2.d, d_done)


if __name__ == "__main__":
    unittest.main()


class BuildPosesTest(unittest.TestCase):
    """build()가 저장 파일({팔: {자리}}) 모양에서 자기 팔의 자리만 컨트롤러에 넘기는지 본다."""

    def test_named_move_for_arm2_is_accepted_with_file_shaped_poses(self):
        import json
        import tempfile
        from pathlib import Path
        import arm_teleop
        import cell_node
        pose = {"x": 150.0, "y": 120.0, "z": 70.0, "a": 0.0, "b": 0.0, "c": 0.0}
        filed = {"arm1": {"rework": {"pose": pose}}, "arm2": {"roller": {"pose": pose, "belt": "line2"}}}
        clock = RealClock()
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "arm_poses.json"
            path.write_text(json.dumps(filed), encoding="utf-8")
            cfg = {"baud": 115200, "arms": {"arm2": dict(S, controller="ctrl2")}}
            with mock.patch.object(arm_teleop, "POSES", path), \
                    mock.patch.object(cell_node.mirobot, "load_config", lambda *a: cfg), \
                    mock.patch.object(cell_node.mirobot, "open_serial", lambda port, baud: FakeSerial(clock)), \
                    mock.patch.object(cell_node.devices, "load", lambda *a: {}), \
                    mock.patch.object(cell_node.devices, "line", lambda *a: {"camera": "cam1"}), \
                    mock.patch.object(cell_node.devices, "resolve", lambda *a: "fake-port"):
                ctrl, line, arm, port = cell_node.build(("ctrl2", "line2", "arm2"))
                try:
                    self.assertEqual(arm, "arm2")
                    self.assertEqual(ctrl.load_poses(), filed["arm2"])
                    ctrl.tick()
                    self.assertIsNone(ctrl.submit({"id": "m", "op": "move", "name": "roller"}))
                finally:
                    ctrl.close()
