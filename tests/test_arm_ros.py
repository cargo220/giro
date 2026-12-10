import json
import threading
import time
import unittest

try:
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import Float32, String
    HAVE_ROS = True
except ImportError:
    HAVE_ROS = False

import calib_arm
from cell_core import CellController
from tests.test_cell_jobs import CALIB, POSES, S
from tests.test_cell_node import POSES_NODE, RealClock, RecSerial, wait
from tests import temp_cell_state  # noqa: E402

setUpModule, tearDownModule = temp_cell_state()

POSE = {"x": 220.0, "y": 0.0, "z": 150.0, "a": 0.0, "b": 0.0, "c": 0.0}


class BlocksAddTest(unittest.TestCase):
    def test_blocks_add_parses_line(self):          # rclpy 없이도 돈다
        b = calib_arm.Blocks(None, lambda s: None)
        b.add("RED@160,120 BLUE@80,90", 1.0)
        self.assertEqual(b.latest(), [("RED", 160, 120), ("BLUE", 80, 90)])
        b.add("", 1.1)
        self.assertEqual(b.latest(), [])


@unittest.skipUnless(HAVE_ROS, "rclpy를 불러올 수 없다")
class RosArmTest(unittest.TestCase):
    def setUp(self):
        import arm_ros
        import cell_node
        self.ctx = Context()
        rclpy.init(context=self.ctx)
        self.cfg = {"arms": {"arm1": dict(S, controller="ctrl1")}}
        self.ser = RecSerial(RealClock())
        self.ctrl = CellController(self.ser, "line1", "arm1", lambda: self.cfg,
                                   lambda: POSES_NODE, lambda part: CALIB)
        self.node = cell_node.CellNode(self.ctrl, "arm1", context=self.ctx)
        self.executor = SingleThreadedExecutor(context=self.ctx)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        self.link = arm_ros.RosLink(context=self.ctx)
        self.arm = arm_ros.RosArm(self.link, self.cfg, "arm1",
                                  devices_cfg={"lines": {"line1": {"namespace": "", "controller": "ctrl1"}}})
        wait(lambda: self.node.done_pub.get_subscription_count() >= 1)
        wait(lambda: self.arm.cmd_pub.get_subscription_count() >= 1)
        self.ctrl.start()
        self.node_stopped = False

    def tearDown(self):
        self.link.close()
        self.executor.shutdown()
        self.thread.join(timeout=3.0)
        self.node.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.ctx)

    def test_status_matches_fake_pose(self):
        st = wait(lambda: self.arm.status())
        self.assertEqual(st["state"], "Idle")
        self.assertAlmostEqual(st["pose"]["x"], 198.67, places=1)
        self.assertEqual(set(st), {"state", "joints", "d", "pose", "pump"})
        self.assertEqual(set(st["joints"]), {"J1", "J2", "J3", "J4", "J5", "J6"})

    def test_goto_sends_single_move_job(self):
        wait(lambda: self.arm.status())
        cid = self.arm.goto(POSE, 150.0, 2000)
        self.assertTrue(self.arm.wait_done(cid, 5.0)["ok"])

    def test_goto_with_name_sends_saved_spot(self):
        wait(lambda: self.arm.status())
        cid = self.arm.goto(POSE, 150.0, 2000, name="rework")   # 이름을 주면 좌표 대신 저장한 자리로 간다
        self.assertTrue(self.arm.wait_done(cid, 5.0)["ok"])
        self.assertEqual((self.ser.pose["x"], self.ser.pose["y"], self.ser.pose["z"]), (150.0, 120.0, 70.0))

    def test_goto_foreign_spot_reports_note(self):
        wait(lambda: self.arm.status())
        self.arm.ctrl.pop_messages()
        cid = self.arm.goto(POSE, 150.0, 2000, name="poly_drop")
        done = self.arm.wait_done(cid, 5.0)
        self.assertTrue(done["ok"])
        self.assertEqual(self.ser.pose["z"], 150.0)
        msgs = wait(lambda: self.arm.ctrl.pop_messages())
        self.assertIn("남의 벨트 위 자리라 안전 높이에서 멈춘다", msgs)   # 조종 칸에도 알린다

    def test_status_idle_while_belt_runs(self):
        wait(lambda: self.arm.status())
        self.assertEqual(self.ctrl.speed(40), "ok")
        st = wait(lambda: self.ser.d > 2.0 and self.arm.status())
        wait(lambda: self.arm.status()["state"] == "Idle")       # 벨트가 돌아도 팔은 Idle이라 도구 키가 먹는다
        self.assertEqual(self.ctrl.state, "Run")

    def test_status_state_mapping(self):
        self.executor.remove_node(self.node)       # 진짜 상태가 끼어들지 않게 한다
        time.sleep(0.1)
        base = {"pose": {"x": 0.0}, "joints": {"J1": 0.0}, "d": 0.0, "pump": 0}
        for state, job, want in (("Idle", {"id": "a"}, "Run"), ("Hold", {"id": "a"}, "Hold"),
                                 ("Alarm", {"id": "a"}, "Alarm"), ("Idle", None, "Idle")):
            self.arm._state = (time.monotonic(), dict(base, state=state, job=job))
            self.assertEqual(self.arm.status()["state"], want, (state, job))

    def test_jog_moves_pose(self):
        wait(lambda: self.arm.status())
        cid = self.arm.jog(5.0, 0.0, 0.0, 0.0, 2000)
        self.assertTrue(self.arm.wait_done(cid, 5.0)["ok"])
        wait(lambda: abs(self.arm.status()["pose"]["x"] - 203.67) < 0.05)

    def test_rejection_reaches_pop_messages(self):
        wait(lambda: self.arm.status())
        self.cfg["arms"]["arm1"]["safe_z_mm"] = None
        self.arm.goto(POSE, None, 2000)
        msgs = wait(lambda: self.arm.ctrl.pop_messages())
        self.assertTrue(any("안전 높이" in m for m in msgs), msgs)

    def test_first_belt_call_reaches_controller(self):
        import arm_ros
        # 막 만든 대리 객체의 첫 belt()가 그대로 닿아야 한다(발견 전 발행으로 사라지면 안 된다).
        fresh = arm_ros.RosArm(self.link, self.cfg, "arm1",
                               devices_cfg={"lines": {"line1": {"namespace": "", "controller": "ctrl1"}}})
        fresh.belt(-12.0)
        wait(lambda: any("D-12" in c for c in self.ser.log))

    def _state_msg(self, log):
        return String(data=json.dumps({"state": "Idle", "pose": {}, "joints": {}, "d": 0, "pump": 0,
                                       "job": None, "log": log}))

    def test_log_skips_backlog_and_survives_node_restart(self):
        self.executor.remove_node(self.node)       # 진짜 상태가 끼어들지 않게 한다
        time.sleep(0.1)
        arm = self.arm
        arm._last_seq = None
        arm.ctrl.pop_messages()
        arm._on_state(self._state_msg([[1, "옛 줄"], [2, "옛 줄2"]]))
        self.assertEqual(arm.ctrl.pop_messages(), [])          # 시작 전 줄은 내지 않는다
        arm._on_state(self._state_msg([[1, "옛 줄"], [2, "옛 줄2"], [3, "새 줄"]]))
        self.assertEqual(arm.ctrl.pop_messages(), ["새 줄"])
        arm._on_state(self._state_msg([[1, "다시 뜬 뒤 첫 줄"]]))   # 번호가 줄었다
        self.assertEqual(arm.ctrl.pop_messages(), ["다시 뜬 뒤 첫 줄"])
        arm._on_state(self._state_msg([[1, "다시 뜬 뒤 첫 줄"], [2, "둘째"]]))
        self.assertEqual(arm.ctrl.pop_messages(), ["둘째"])

    def test_stale_state_is_none(self):
        wait(lambda: self.arm.status())
        self.executor.remove_node(self.node)
        time.sleep(1.2)
        self.assertIsNone(self.arm.status())

    def test_ros_blocks_feeds_add(self):
        import arm_ros
        blocks = arm_ros.RosBlocks(self.link, "")
        pub = self.link.node.create_publisher(String, "blocks", 10)
        wait(lambda: pub.get_subscription_count() >= 1)
        pub.publish(String(data="RED@160,120"))
        wait(lambda: (blocks.poll(), blocks.latest())[1])
        self.assertEqual(blocks.latest(), [("RED", 160, 120)])


@unittest.skipUnless(HAVE_ROS, "rclpy를 불러올 수 없다")
class RosLinkSignalTest(unittest.TestCase):
    SCRIPT = """
import os, signal, sys, time
sys.path.insert(0, %r)
import rclpy
from std_msgs.msg import String
import arm_ros
link = arm_ros.RosLink(signals=False)
pub = link.node.create_publisher(String, "/sigtest_%s", 10)
try:
    os.kill(os.getpid(), signal.SIGINT)
    time.sleep(1.0)
    print("no interrupt")
except KeyboardInterrupt:
    pub.publish(String(data="stop"))      # Ctrl+C 뒤에도 보낼 수 있어야 한다
    print("published", rclpy.ok())
link.close()
"""

    def test_ctrl_c_keeps_link_usable(self):
        import os
        import subprocess
        import sys
        import uuid
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        out = subprocess.run([sys.executable, "-c", self.SCRIPT % (root, uuid.uuid4().hex[:8])],
                             capture_output=True, text=True, timeout=30)
        self.assertIn("published True", out.stdout, out.stdout + out.stderr)


if __name__ == "__main__":
    unittest.main()
