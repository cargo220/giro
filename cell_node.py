#!/usr/bin/env python3
# 다기능 컨트롤러 하나(벨트 D축 + 그 컨트롤러의 팔)를 포트 하나로 다루는 노드다.
# 벨트 토픽은 conveyor_node.py와 같고, 팔은 /armN/cmd·done·state(JSON 문자열)로 더한다.
# 통신은 cell_core.CellController가 하고, 이 노드는 토픽과 연결만 한다.
# colcon 빌드 없이 ROS 2 Humble 환경을 불러온 셸에서 바로 실행한다.
#
#   python3 cell_node.py --ros-args -p controller:=ctrl2 -p line:=line2 -r __ns:=/line2
#   python3 cell_node.py --ros-args -p controller:=ctrl1 -p arm:=arm1 -p pause_sec:=0.0
# controller는 config/devices.json의 컨트롤러 이름이다. line을 비우면 그 컨트롤러를 쓰는 라인,
# arm을 비우면 config/arms.json에서 그 컨트롤러의 팔을 찾는다. arm:=none이면 팔 없이 벨트만 둔다.
# 보정 파일은 라인의 카메라로 config/calib-<팔>-<카메라>[-<부품>].json을 읽는다.
#
# 구독(라인 namespace 아래)
#   conveyor/speed  std_msgs/Int32    -100~100, 부호가 방향, 0이 정지
#   conveyor/stop   std_msgs/Empty    바로 정지
#   conveyor/home   std_msgs/Empty    벨트를 세우고 Mirobot 원점 복귀($H). 팔 작업 중에는 보내지 않는다
#   conveyor/move   std_msgs/Float32  벨트를 mm만큼 한 번에 옮긴다. 다른 팔이 이 벨트를 잡고 있으면 풀린 뒤 적용한다
#   blocks          std_msgs/String   블럭이 새로 보이면 벨트를 pause_sec 초 세웠다가 원래 속도로 돌린다(0이면 쓰지 않는다)
# 발행(라인 namespace 아래)
#   conveyor/state     std_msgs/Int32    보드가 받아들인 마지막 속도, 1초마다와 바뀔 때
#   conveyor/position  std_msgs/Float32  D축 위치(mm), 0.1초마다
#   conveyor/moving    std_msgs/Bool     벨트 이동이 남았는지, 0.1초마다
#   line/arm_busy      std_msgs/Bool     이 컨트롤러의 팔이 작업 중이거나 다른 팔이 이 벨트를 잡고 있는지, 0.1초마다.
#                                        line_controller_node.py가 받아 그동안 자동 정렬·공급을 멈춘다
# 팔(절대 이름, 팔이 있을 때)
#   /<arm>/cmd    구독 String JSON {"id", "op", ...}. 깨졌거나 id·op가 없으면 done에 "명령 형식"
#   /<arm>/state  발행 String JSON(arm_state()), 0.2초마다
#   /<arm>/done   발행 String JSON {"id", "op", "ok", "reason"}, 0.1초마다 끝난 작업을 비운다
# 벨트 잡기(모든 컨트롤러 노드가 같이 쓰는 절대 이름)
#   /cell/belt_hold        구독·발행 String JSON {"line", "holder", "on"}. 자기 라인이면 hold/release
#   /cell/belt_hold_state  구독·발행 String JSON(hold_state()), 0.2초마다. 라인마다 마지막 상태를 둔다

import json
import signal
import threading
import time

import serial
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import Bool, Empty, Float32, Int32, String

import arm_calib
import arm_teleop
import devices
import mirobot
from cell_core import CellController
from conveyor import SPEED_LIMIT

FOREIGN_FRESH_SEC = 0.5      # 남의 잡기 상태를 이만큼 안에 받아야 믿는다


class CellNode(Node):
    def __init__(self, controller, arm, pause_sec=0.0, namespace=None, context=None):
        super().__init__("cell", namespace=namespace, context=context)
        self.controller = controller
        self.arm = arm
        self.pause_sec = float(pause_sec)
        self.current = None
        self.seeing = False
        self.resume_speed = None
        self.resume_at = None
        self._hold_states = {}       # {라인: (상태, 받은 시각)}
        self._hold_asked = {}        # {라인: 지금 잡기를 처음 요청한 시각}. 그 뒤에 받은 상태만 믿는다
        self._hold_lock = threading.Lock()
        controller.request_hold = self.request_hold
        controller.foreign_held = self.foreign_held

        self.state_pub = self.create_publisher(Int32, "conveyor/state", 10)
        self.position_pub = self.create_publisher(Float32, "conveyor/position", 10)
        self.moving_pub = self.create_publisher(Bool, "conveyor/moving", 10)
        self.arm_busy_pub = self.create_publisher(Bool, "line/arm_busy", 10)
        self.create_subscription(Int32, "conveyor/speed", self.on_speed, 10)
        self.create_subscription(Empty, "conveyor/stop", self.on_stop, 10)
        self.create_subscription(Empty, "conveyor/home", self.on_home, 10)
        self.create_subscription(Float32, "conveyor/move", self.on_move, 10)
        self.create_subscription(String, "blocks", self.on_blocks, 10)
        self.create_timer(0.1, self.publish_motion)
        self.create_timer(1.0, self.publish_state)
        self.create_timer(0.05, self.check_resume)

        self.done_pub = None
        if arm:
            self.done_pub = self.create_publisher(String, "/%s/done" % arm, 10)
            self.arm_state_pub = self.create_publisher(String, "/%s/state" % arm, 10)
            self.create_subscription(String, "/%s/cmd" % arm, self.on_cmd, 10)
            self.create_timer(0.2, self.publish_arm_state)
            self.create_timer(0.1, self.publish_done)

        self.hold_pub = self.create_publisher(String, "/cell/belt_hold", 10)
        self.hold_state_pub = self.create_publisher(String, "/cell/belt_hold_state", 10)
        self.create_subscription(String, "/cell/belt_hold", self.on_hold, 10)
        self.create_subscription(String, "/cell/belt_hold_state", self.on_hold_state, 10)
        self.create_timer(0.2, self.publish_hold_state)

        # 노드가 뜰 때 벨트가 이전 속도로 돌고 있을 수 있어 먼저 세운다.
        self.apply(0)

    # ----- 벨트 -----
    def apply(self, value):
        value = max(-SPEED_LIMIT, min(SPEED_LIMIT, int(value)))
        reply = self.controller.speed(value)
        if reply == "alarm":
            # 원점 복귀 전이라 벨트가 이동을 받지 않는다. 팔이 움직이니 사람이 직접 한다.
            self.get_logger().error("Mirobot이 Alarm이다. 팔 주변을 비우고 원점 복귀($H)부터 한다")
        elif reply == "hold":
            # 일시 정지다. 풀면 남아 있던 동작이 이어서 돌 수 있어 사람이 직접 푼다.
            self.get_logger().error("Mirobot이 Hold(일시 정지)다. 팔 주변을 비우고 컨트롤러에서 해제한다")
        elif reply == "home":
            self.get_logger().warn("Mirobot이 원점 복귀 중이다. 끝난 뒤 다시 출발한다")
        elif reply == "deferred":
            self.get_logger().warn("다른 팔이 이 벨트를 잡고 있어 풀린 뒤 속도 %d를 적용한다" % value)
        elif reply:
            self.current = value
            self.get_logger().info("속도 %d 응답 %s" % (value, reply))
        else:
            # 응답이 없으면 보드가 받았는지 모른다. state는 바꾸지 않는다.
            self.get_logger().warn("속도 %d 응답 없음" % value)
        self.publish_state()

    def on_speed(self, msg):
        # 사람이 속도를 주면 블럭 때문에 기다리던 재가동은 버린다.
        self.resume_at = None
        self.apply(msg.data)

    def on_stop(self, _msg):
        self.resume_at = None
        self.apply(0)

    def on_home(self, _msg):
        # 키보드 창이 한 번 더 확인받고 보낸다. 노드는 받은 대로 실행한다.
        self.resume_at = None
        reply = self.controller.home()
        if reply == "ok":
            self.current = 0
            self.get_logger().info("원점 복귀 시작. 팔이 움직인다")
        elif reply == "hold":
            self.get_logger().error("Hold(일시 정지) 중에는 원점 복귀를 보내지 않는다. 컨트롤러에서 먼저 해제한다")
        elif reply == "busy":
            self.get_logger().warn("팔 작업 중에는 원점 복귀를 보내지 않는다")
        else:
            self.get_logger().warn("이미 원점 복귀 중이다")
        self.publish_state()

    def on_move(self, msg):
        self.resume_at = None
        reply = self.controller.move(msg.data)
        if reply == "ok":
            self.current = 0
            self.get_logger().info("벨트 %.1f mm 이동" % msg.data)
        elif reply == "deferred":
            self.get_logger().warn("다른 팔이 이 벨트를 잡고 있어 풀린 뒤 %.1f mm 이동한다" % msg.data)
        else:
            self.get_logger().error("벨트 이동을 받지 않는다: Mirobot %s" % reply)
        self.publish_state()

    def publish_motion(self):
        position = self.controller.position
        if position is not None:
            self.position_pub.publish(Float32(data=float(position)))
        self.moving_pub.publish(Bool(data=bool(self.controller.moving)))
        self.arm_busy_pub.publish(Bool(data=self.line_busy()))

    def line_busy(self):
        """이 라인 앞에서 팔이 일하는 중인가. 이 컨트롤러의 팔이 작업 중이거나, 다른 팔이 이 벨트를 잡고 있으면 True.
        그동안 자동 라인이 팔이 들고 가는 부품을 새 부품으로 보고 벨트를 움직이지 않게 한다(2026-12-10)."""
        try:
            if self.arm and self.controller.arm_state().get("job") is not None:
                return True
            return bool(self.controller.hold_state().get("held_by"))
        except Exception:
            return False

    def on_blocks(self, msg):
        seeing = bool(msg.data.strip())
        # 안 보이다가 보이는 순간에만 세운다. 카메라는 같은 결과를 반복해 보낸다.
        newly = seeing and not self.seeing
        self.seeing = seeing
        if not newly or self.pause_sec <= 0 or self.resume_at is not None:
            return
        if not self.current:
            # 벨트가 이미 서 있으면 다시 돌릴 속도가 없다.
            return
        self.get_logger().info("블럭 %s, %.1f초 정지" % (msg.data, self.pause_sec))
        self.resume_speed = self.current
        self.apply(0)
        self.resume_at = self.get_clock().now().nanoseconds / 1e9 + self.pause_sec

    def check_resume(self):
        if self.resume_at is None:
            return
        if self.get_clock().now().nanoseconds / 1e9 < self.resume_at:
            return
        self.resume_at = None
        self.get_logger().info("재가동 %d" % self.resume_speed)
        self.apply(self.resume_speed)

    def publish_state(self):
        if self.current is not None:
            self.state_pub.publish(Int32(data=self.current))

    # ----- 팔 -----
    def on_cmd(self, msg):
        try:
            cmd = json.loads(msg.data)
        except ValueError:
            cmd = None
        if not isinstance(cmd, dict) or "id" not in cmd or "op" not in cmd:
            self._publish_done({"id": cmd.get("id") if isinstance(cmd, dict) else None,
                                "op": cmd.get("op") if isinstance(cmd, dict) else None,
                                "ok": False, "reason": "명령 형식"})
            self.get_logger().warn("팔 명령 형식이 맞지 않는다: %s" % msg.data[:80])
            return
        reason = self.controller.submit(cmd)
        if reason is not None:
            self.get_logger().warn("팔 명령 %s 거절: %s" % (cmd.get("id"), reason))

    def _publish_done(self, done):
        self.done_pub.publish(String(data=json.dumps(done, ensure_ascii=False)))

    def publish_done(self):
        for done in self.controller.pop_done():
            if not done["ok"]:
                self.get_logger().warn("팔 작업 %s 실패: %s" % (done["id"], done["reason"]))
            elif done["reason"]:
                self.get_logger().info("팔 작업 %s: %s" % (done["id"], done["reason"]))
            self._publish_done(done)

    def publish_arm_state(self):
        self.arm_state_pub.publish(String(data=json.dumps(self.controller.arm_state(), ensure_ascii=False)))

    # ----- 벨트 잡기 -----
    def request_hold(self, line, holder, on):
        """이 컨트롤러의 팔이 남의 벨트를 잡아 달라(풀어 달라)고 알린다. 컨트롤러 스레드에서 부른다."""
        with self._hold_lock:
            if on:
                # 이어서 다시 보내는 요청은 처음 시각을 그대로 둔다. 놓을 때까지가 한 번의 잡기다.
                self._hold_asked.setdefault(line, time.monotonic())
            else:
                self._hold_asked.pop(line, None)
        self.hold_pub.publish(String(data=json.dumps({"line": line, "holder": holder, "on": bool(on)})))

    def on_hold(self, msg):
        try:
            req = json.loads(msg.data)
            line, holder, on = req["line"], req["holder"], bool(req["on"])
        except (ValueError, KeyError, TypeError):
            return
        if line != self.controller.line:
            return
        if on:
            self.controller.hold(holder)
        else:
            self.controller.release(holder)

    def publish_hold_state(self):
        self.hold_state_pub.publish(String(data=json.dumps(self.controller.hold_state())))

    def on_hold_state(self, msg):
        try:
            state = json.loads(msg.data)
            line = state["line"]
        except (ValueError, KeyError, TypeError):
            return
        with self._hold_lock:
            self._hold_states[line] = (state, time.monotonic())

    def foreign_held(self, line, holder):
        """그 라인이 holder에게 잡혀 서 있다고, 이번 잡기를 요청한 뒤 0.5초 안에 알려 왔는가.
        요청 전에 받은 상태(앞 작업의 잡기가 풀리기 전 상태일 수 있다)는 믿지 않는다."""
        with self._hold_lock:
            entry = self._hold_states.get(line)
            asked = self._hold_asked.get(line)
        if entry is None or asked is None:
            return False
        state, at = entry
        return (at > asked and time.monotonic() - at <= FOREIGN_FRESH_SEC
                and holder in state.get("held_by", []) and bool(state.get("stopped")))

    def shutdown(self):
        # Ctrl+C로 끝나도 벨트를 세우고 포트를 닫는다. 남의 벨트를 잡고 있었으면 보낸 팔 이동의 기한까지
        # (길어야 3초) 잡기를 이어 간 뒤 놓는다(CellController.close).
        self.controller.close()


def build(node_params):
    """파라미터로 CellController를 만든다. 포트를 열어서 SerialException이 날 수 있다."""
    controller_name, line, arm = node_params
    cfg = mirobot.load_config()
    dev = devices.load()
    if not line:
        line, _ = devices.line_for_controller(controller_name, dev)
    if not line:
        raise serial.SerialException("컨트롤러 %s를 쓰는 라인이 config/devices.json에 없다" % controller_name)
    if arm == "none":
        arm = None
    elif not arm:
        arm = mirobot.arm_for_controller(cfg, controller_name)
    camera = devices.line(line, dev).get("camera")
    port = devices.resolve("controller", controller_name, dev)
    ser = mirobot.open_serial(port, cfg["baud"])
    # 저장 파일은 {팔: {자리: …}} 모양이다. 컨트롤러는 자기 팔의 {자리: …}만 이름으로 찾는다.
    ctrl = CellController(
        ser, line, arm, mirobot.load_config, lambda: arm_teleop.load_poses().get(arm, {}),
        lambda part: arm_calib.load(arm_calib.calib_path(arm, camera, part)))
    return ctrl, line, arm, port


def main():
    # Ctrl+C(SIGINT)는 rclpy가 아니라 파이썬이 KeyboardInterrupt로 받게 한다. rclpy 처리기는 Ctrl+C에 context를
    # 먼저 닫아, 닫는 동안 남의 벨트 잡기를 이어 가거나 놓는다는 요청을 보낼 수 없다. SIGTERM은 rclpy가 받는다.
    rclpy.init(signal_handler_options=SignalHandlerOptions.SIGTERM)
    # 파라미터는 노드가 있어야 읽으므로 임시 노드로 먼저 읽는다.
    probe = rclpy.create_node("cell_params")
    controller_name = probe.declare_parameter("controller", "ctrl1").value
    line = probe.declare_parameter("line", "").value
    arm = probe.declare_parameter("arm", "").value
    pause_sec = float(probe.declare_parameter(
        "pause_sec", 0.0, ParameterDescriptor(dynamic_typing=True)).value)
    probe.destroy_node()
    try:
        ctrl, line, arm, port = build((controller_name, line, arm))
    except serial.SerialException as exc:
        print("컨트롤러 포트를 열지 못했다: %s" % exc)
        rclpy.shutdown()
        return 1
    ctrl.start()
    node = CellNode(ctrl, arm, pause_sec)
    node.get_logger().info("컨트롤러 %s %s 벨트%s" % (
        controller_name, port, " + 팔 %s" % arm if arm else ""))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl+C는 KeyboardInterrupt로, SIGTERM은 rclpy가 context를 닫아 ExternalShutdownException으로 온다.
        pass
    except Exception:
        # SIGTERM이 발행 콜백 도중에 오면 이미 닫힌 context로 발행하다 오류가 난다.
        if rclpy.ok():
            raise
    finally:
        # 터미널 Ctrl+C는 노드에 한 번, launch를 거쳐 한 번 더 온다. 정리 중에는 받지 않는다.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
