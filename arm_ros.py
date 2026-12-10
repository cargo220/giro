#!/usr/bin/env python3
# 셀 런치가 시리얼 포트를 쥐고 있을 때, 조종·보정 도구가 ROS로 팔을 다루게 하는 대리 객체다.
# RosArm은 mirobot.Arm과 같은 이름·메서드를 가지고 /<팔>/state·cmd·done(String JSON)으로 말한다.
# RosBlocks는 라인의 /blocks 토픽을 calib_arm.Blocks와 같은 모양으로 읽는다.
# colcon 빌드 없이 ROS 2 Humble 환경을 불러온 셸에서 쓴다.

import json
import threading
import time
import uuid
from collections import deque

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float32, String

import calib_arm
import devices

STATE_FRESH_SEC = 1.0       # 이 시간 안에 상태를 받아야 믿는다
BELT_DISCOVER_SEC = 1.0     # 벨트 구독자가 보이길 기다리는 최대 시간
MAX_DONE = 200              # 기억해 둘 done 개수


class RosLink:
    """rclpy 노드 하나와 그것을 돌리는 백그라운드 스레드. 다른 곳이 이미 rclpy.init을 했으면 init을 건너뛴다.
    signals=False면 rclpy의 Ctrl+C 처리기를 깔지 않는다. 그러면 Ctrl+C가 보통의 KeyboardInterrupt로만 와서
    그 뒤에도 토픽을 보낼 수 있다(rclpy 처리기는 Ctrl+C에 context를 닫아 그 뒤 발행이 실패한다)."""

    def __init__(self, context=None, signals=True):
        self._own_init = False
        if context is None and not rclpy.ok():
            rclpy.init(signal_handler_options=None if signals else SignalHandlerOptions.NO)
            self._own_init = True
        self.context = context
        self.node = rclpy.create_node("arm_tool", context=context)
        self.executor = SingleThreadedExecutor(context=context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, name="arm-tool-ros", daemon=True)
        self.thread.start()
        self._closed = False

    def close(self):
        if self._closed:
            return
        self._closed = True
        self.executor.shutdown()
        self.thread.join(timeout=3.0)
        self.node.destroy_node()
        if self._own_init and rclpy.ok():
            rclpy.shutdown()


class _Ctrl:
    """Teleop이 arm.ctrl.pop_messages()로 부르는 자리다."""

    def __init__(self):
        self._lock = threading.Lock()
        self._lines = []

    def add(self, line):
        with self._lock:
            self._lines.append(line)

    def pop_messages(self):
        with self._lock:
            out, self._lines = self._lines, []
            return out


class RosArm:
    def __init__(self, link, cfg, name, devices_cfg=None):
        self.link = link
        self.name = name
        self.label = cfg["arms"][name].get("label", "")
        self.controller = cfg["arms"][name].get("controller")
        self.devices_cfg = devices_cfg
        self.ctrl = _Ctrl()
        self._lock = threading.Lock()
        self._state = None          # (받은 시각, 사전)
        self._last_seq = None       # None이면 아직 상태를 못 받은 것
        self._done = {}
        self._order = deque()
        self._belt_pub = None
        node = link.node
        _, line = devices.line_for_controller(self.controller, devices_cfg)
        if line is not None:
            ns = (line.get("namespace") or "").strip("/")
            topic = "/%s/conveyor/move" % ns if ns else "/conveyor/move"
            self._belt_pub = node.create_publisher(Float32, topic, 10)
        self.cmd_pub = node.create_publisher(String, "/%s/cmd" % name, 10)
        node.create_subscription(String, "/%s/state" % name, self._on_state, 10)
        node.create_subscription(String, "/%s/done" % name, self._on_done, 10)

    # ----- 받기 -----
    def _on_state(self, msg):
        try:
            st = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(st, dict):
            return
        with self._lock:
            self._state = (time.monotonic(), st)
            log = [(e[0], e[1]) for e in st.get("log") or []]
            top = max((q for q, _ in log), default=0)
            if self._last_seq is None:
                # 도구를 띄우기 전의 줄은 새 소식이 아니다.
                self._last_seq = top
                return
            if top < self._last_seq:
                self._last_seq = 0          # 노드가 다시 떠서 번호가 처음부터 시작했다
            for seq, line in log:
                if seq > self._last_seq:
                    self.ctrl.add(line)
            self._last_seq = max(self._last_seq, top)

    def _on_done(self, msg):
        try:
            done = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(done, dict):
            return
        with self._lock:
            cid = done.get("id")
            if cid not in self._done:
                self._order.append(cid)
                while len(self._order) > MAX_DONE:
                    self._done.pop(self._order.popleft(), None)
            self._done[cid] = done
        if not done.get("ok"):
            self.ctrl.add(done.get("reason") or "작업 실패")
        elif done.get("reason"):
            self.ctrl.add(done["reason"])     # 성공했지만 알릴 말(남의 벨트 위 자리라 안전 높이에서 멈춤 등)

    def status(self):
        with self._lock:
            got = self._state
        if got is None or time.monotonic() - got[0] > STATE_FRESH_SEC:
            return None
        st = got[1]
        if st.get("pose") is None or st.get("joints") is None:
            return None
        # 노드의 state는 팔 자신의 상태다(벨트만 돌면 Idle). 작업 중이면 Hold·Alarm·Home이 아닌 한 Run이다.
        state = st["state"]
        if st.get("job") is not None and state not in ("Hold", "Alarm", "Home"):
            state = "Run"
        return {"state": state,
                "joints": dict(st["joints"]), "d": st["d"],
                "pose": dict(st["pose"]), "pump": st["pump"]}

    # ----- 보내기 -----
    def send(self, cmd):
        cid = uuid.uuid4().hex[:8]
        self.cmd_pub.publish(String(data=json.dumps(dict(cmd, id=cid), ensure_ascii=False)))
        return cid

    def wait_done(self, cid, timeout):
        end = time.monotonic() + timeout
        while True:
            with self._lock:
                if cid in self._done:
                    return self._done[cid]
            if time.monotonic() >= end:
                return None
            time.sleep(0.02)

    def jog(self, dx, dy, dz, dc, feed=None):
        return self.send({"op": "jog", "dx": dx, "dy": dy, "dz": dz, "dc": dc})

    def jog_joint(self, joint, deg, feed=None):
        # 속도는 노드가 설정(joint_feed_deg_min)에서 정한다.
        return self.send({"op": "jog_joint", "joint": joint, "deg": deg})

    def goto(self, target, safe_z=None, feed=None, name=None):
        # 안전 높이와 속도는 노드가 그 팔 설정으로 정한다. 저장한 자리면 이름으로 보낸다.
        # 노드가 그 자리의 벨트 표시를 읽어, 다른 컨트롤러의 벨트 위면 내려가지 않고 안전 높이에서 멈춘다.
        if name:
            return self.send({"op": "move", "name": name})
        return self.send({"op": "move", "pose": target})

    def move_to(self, pose, feed=None):
        return self.goto(pose, None, feed)

    def pump(self, mode):
        return self.send({"op": "pump", "mode": mode})

    def home(self):
        return self.send({"op": "home"})

    def resume(self):
        return self.send({"op": "resume"})

    def belt(self, mm):
        """이 팔 컨트롤러의 벨트(D축)를 mm만큼 옮긴다."""
        if self._belt_pub is None:
            raise RuntimeError("컨트롤러 %s를 쓰는 라인이 없다" % self.controller)
        # 발견이 끝나기 전에 보내면 첫 명령이 사라진다. 구독자가 보일 때까지 잠깐 기다린다.
        end = time.monotonic() + BELT_DISCOVER_SEC
        while self._belt_pub.get_subscription_count() == 0 and time.monotonic() < end:
            time.sleep(0.02)
        self._belt_pub.publish(Float32(data=float(mm)))


def open_ros_arms(cfg, only=None, signals=True):
    """(RosLink, {이름: RosArm})을 돌려준다. only를 주면 그 팔만 만든다. signals는 RosLink와 같다."""
    link = RosLink(signals=signals)
    arms = {name: RosArm(link, cfg, name) for name in cfg["arms"] if only is None or name == only}
    return link, arms


class RosBlocks:
    """calib_arm.Blocks와 같은 poll·latest·stable. 라인의 /blocks 문자열을 받아 add로 넣는다."""

    def __init__(self, link, namespace=""):
        self._blocks = calib_arm.Blocks(None, lambda s: None)
        self._queue = deque()
        self.lines = 0      # 받은 줄 수. 0이면 카메라가 멈춘 것이다(물건이 없어도 줄은 온다)
        topic = ("/%s/blocks" % namespace.strip("/")) if namespace else "/blocks"
        link.node.create_subscription(String, topic, lambda m: self._queue.append((time.time(), m.data)), 10)

    def poll(self):
        while self._queue:
            self.lines += 1
            now, text = self._queue.popleft()
            self._blocks.add(text, now)

    def latest(self):
        return self._blocks.latest()

    def stable(self):
        return self._blocks.stable()
