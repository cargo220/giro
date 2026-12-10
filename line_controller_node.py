#!/usr/bin/env python3
# 블럭 인식과 벨트를 잇는 자동 라인 노드다. 벨트는 conveyor_node.py에 토픽으로만 시킨다.
#
#   python3 line_controller_node.py --ros-args --params-file config/line.yaml
#
# 원리
#   - 블럭마다 ID를 붙여 프레임을 넘어 따라간다. 벨트가 움직인 거리(mm × px_per_mm)로
#     다음 위치를 예측해 이어 붙인다.
#   - 서로 cluster_gap_px 안에 있는 블럭은 한 덩어리다. 붙어서 온 블럭은 덩어리째 다룬다.
#   - 카메라 쪽 끝에 가장 가까운 덩어리를 목표로 삼아 그 중심을 측정 범위 중앙에 세운다.
#   - 세운 뒤에는 덩어리 안 블럭마다 ID·색·좌표를 낸다. 하나를 치워도 그 덩어리 블럭이 남아
#     있으면 그대로 서 있고, 다 치워지면 다음 덩어리로 간다. 뒤 덩어리가 이미 측정 범위 안에
#     들어와 있어도 세운 덩어리의 ID만 보고 판단하므로, 뒤 덩어리는 다시 정렬해 중앙에 세운다.
#   - 벨트 끝 너머에는 아무것도 없다. 치우지 않은 블럭을 내보내지 않는다.
#
# 상태  manual → feed → align → hold → feed ...
#   manual  아무것도 시키지 않는다. 키보드로 직접 움직인다
#   feed    벨트를 카메라 쪽으로 돌린다. 덩어리가 중앙 approach_px 앞에 오면 세운다
#   align   선 뒤 덩어리 중심과 중앙의 차이를 mm로 바꿔 한 번에 옮긴다. tolerance_px 안이면 hold
#           잴 때는 벨트가 서고 settle_sec 지난 뒤 align_samples장의 가운데값을 쓴다(한 장은 1 px씩 흔들린다).
#           앞서 보낸 이동에 실제로 몇 px 움직였는지로 다음 이동의 px/mm를 고친다(부품 미끄럼·px_per_mm 오차).
#   hold    정렬한 덩어리의 블럭(ID)이 남아 있는 동안 서 있는다. 다 치워지면 다음 덩어리가
#           이미 가까우면 align, 아니면 feed
#
# 팔 작업 중 멈춤
#   cell_node.py가 line/arm_busy를 True로 내는 동안(그 컨트롤러의 팔이 작업 중이거나 다른 팔이 이 벨트를 잡음)은
#   벨트를 세우고 공급·정렬 판단을 하지 않는다. 팔이 들어 올리는 부품을 새 부품으로 보고 정렬 명령을 잇달아
#   보내던 것을 막는다(2026-12-10 현장: 집는 사이 7.0 → 5.5 → −5.5 → −7.8 mm). 작업이 끝나고 arm_clear_sec이 지나면
#   팔·부품이 남긴 추적을 버리고 새로 본 뒤 하던 상태를 잇는다. 신호가 arm_busy_fresh_sec 넘게 안 오면 믿지 않는다.
#
# 카메라 끊김
#   카메라는 물건이 없어도 매 장 /blocks 줄을 낸다. 줄이 camera_silent_sec 넘게 안 오면 카메라가 멈춘 것이다.
#   그동안은 벨트를 세우고 판단을 미룬다. 끊기기 전 추적은 갱신도 지워지지도 않아, 그대로 두면 공급이 못 본 부품을
#   롤러까지 밀거나(추적이 있으니 공급 시간 제한도 안 걸림) 정렬이 끝없이 기다렸다(2026-12-10 cam1 센서 멈춤).
#   줄이 다시 오면 하던 일을 잇는다. 벨트가 서 있었으니 같은 부품은 같은 ID로 다시 이어진다. 보드가 센서를 다시 켜는
#   공백(약 6초)과 block_bridge가 스크립트를 다시 올리는 공백(15초 + 켜기)을 견디고, camera_give_up_sec 넘으면 자동을 끈다.
#   카메라 줄이 안 올 때는 자동을 켜지 않는다(끊기기 전 추적으로 정렬 자리를 고르지 않게).
#
# 구독  /blocks String, /conveyor/position Float32, /conveyor/moving Bool, /line/auto Bool, /line/arm_busy Bool
# 발행  /conveyor/speed Int32, /conveyor/move Float32
#       /line/state   String  "manual" "feed" "align" "hold 2" 같은 상태, 바뀔 때와 1초마다
#       /line/targets String  hold 중 세운 덩어리의 블럭 목록 JSON [{"id":3,"color":"RED","x":180,"y":130}], 바뀔 때와 1초마다

import json
import re
import signal
import statistics
import time
from collections import deque

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import Bool, Float32, Int32, String

BLOCK_RE = re.compile(r"([A-Z]+)@(-?\d+),(-?\d+)")


class Track:
    def __init__(self, track_id, color, x, y, now, belt_d):
        self.id = track_id
        self.color = color
        self.x = x
        self.y = y
        self.seen = now
        self.belt_d = belt_d
        self.hist = deque([(now, x, y, belt_d)], maxlen=40)   # 최근 검출 (시각, x, y, 그때 벨트 D)

    def update(self, color, x, y, now, belt_d):
        self.color, self.x, self.y, self.seen, self.belt_d = color, x, y, now, belt_d
        self.hist.append((now, x, y, belt_d))


class LineController(Node):
    def __init__(self):
        super().__init__("line_controller")
        # 30과 30.0처럼 정수·실수가 섞여 와도 받도록 형을 고정하지 않는다.
        p = lambda name, value: self.declare_parameter(
            name, value, ParameterDescriptor(dynamic_typing=True)).value
        # 1단계 측정값. 벨트 방향이 화면의 어느 축인지와, D 1 mm에 그 축이 몇 px 움직이는지(부호 포함).
        self.axis = p("axis", "x")
        if self.axis not in ("x", "y"):
            # 따옴표 없는 y는 YAML에서 참이 된다. 잘못 읽히면 바로 멈춘다.
            raise ValueError("axis는 \"x\" 또는 \"y\"여야 한다: %r" % (self.axis,))
        self.px_per_mm = float(p("px_per_mm", 1.0))
        # 카메라 쪽으로 보내는 D 방향. 키보드로 보니 음수가 카메라 쪽이다.
        self.camera_dir = -1 if int(p("camera_direction", -1)) < 0 else 1
        self.center = (float(p("center_x", 189.0)), float(p("center_y", 134.0)))
        self.feed_speed = abs(int(p("feed_speed", 30)))
        self.approach_px = float(p("approach_px", 40.0))
        self.tolerance_px = float(p("tolerance_px", 5.0))
        self.max_align = int(p("max_align", 3))
        self.cluster_gap_px = float(p("cluster_gap_px", 45.0))
        self.match_px = float(p("match_px", 30.0))
        self.lost_sec = float(p("lost_sec", 1.0))
        self.clear_sec = float(p("clear_sec", 1.0))
        self.settle_sec = float(p("settle_sec", 0.4))
        # 정렬 잴 때 모을 검출 수와, 모으기를 기다리는 최대 시간(초). 모자라면 있는 만큼으로 잰다.
        self.align_samples = int(p("align_samples", 6))
        self.align_sample_sec = float(p("align_sample_sec", 1.5))
        # 공급 중 이 시간 동안 블럭이 하나도 안 보이면 벨트를 세운다. 못 본 블럭을 끝으로 밀어내지 않는다.
        self.feed_timeout_sec = float(p("feed_timeout_sec", 30.0))
        start_auto = bool(p("auto", False))

        self.tracks = {}
        self.next_id = 1
        self.belt_d = None
        self.belt_moving = False
        self.last_blocks = 0.0
        self.state = "manual"
        self.align_tries = 0
        self.align_prev = None
        self.align_gain = None
        self.align_wait_since = None
        self.empty_since = None
        self.hold_ids = set()
        self.last_targets = None
        self.last_target_key = None
        self.last_report = 0.0
        self.belt_speed = None
        self.want_speed = None
        self.last_speed_send = 0.0
        self.feed_since = None
        # auto:=true여도 벨트 노드가 위치를 내기 시작한 뒤에 켠다. 먼저 보낸 명령은 연결 전이라 사라진다.
        self.pending_auto = start_auto
        # 팔 작업 중 멈춤
        self.arm_clear_sec = float(p("arm_clear_sec", 1.5))
        self.arm_busy_fresh_sec = float(p("arm_busy_fresh_sec", 1.0))
        self.arm_busy = False
        self.arm_busy_at = 0.0
        self.paused = False
        self.resume_at = None
        # 카메라 끊김
        self.camera_silent_sec = float(p("camera_silent_sec", 1.0))
        self.camera_give_up_sec = float(p("camera_give_up_sec", 40.0))
        self.camera_gap_since = None

        self.speed_pub = self.create_publisher(Int32, "conveyor/speed", 10)
        self.move_pub = self.create_publisher(Float32, "conveyor/move", 10)
        self.state_pub = self.create_publisher(String, "line/state", 10)
        self.targets_pub = self.create_publisher(String, "line/targets", 10)
        self.create_subscription(String, "blocks", self.on_blocks, 10)
        self.create_subscription(Float32, "conveyor/position", self.on_position, 10)
        self.create_subscription(Bool, "conveyor/moving", self.on_moving, 10)
        self.create_subscription(Int32, "conveyor/state", self.on_belt_speed, 10)
        self.create_subscription(Bool, "line/auto", self.on_auto, 10)
        self.create_subscription(Bool, "line/arm_busy", self.on_arm_busy, 10)
        self.create_timer(0.05, self.tick)
        self.get_logger().info(
            "라인 제어: 축 %s, %.2f px/mm, 중앙 (%.0f, %.0f), 카메라 쪽 D%s"
            % (self.axis, self.px_per_mm, self.center[0], self.center[1],
               "-" if self.camera_dir < 0 else "+"))

    # ── 입력 ──────────────────────────────────────────────

    def on_position(self, msg):
        self.belt_d = msg.data

    def on_moving(self, msg):
        self.belt_moving = msg.data

    def on_belt_speed(self, msg):
        self.belt_speed = msg.data

    def on_auto(self, msg):
        self.set_auto(msg.data)

    def on_arm_busy(self, msg):
        self.arm_busy = bool(msg.data)
        self.arm_busy_at = time.time()

    def on_blocks(self, msg):
        now = time.time()
        self.last_blocks = now
        found = [(c, float(x), float(y)) for c, x, y in BLOCK_RE.findall(msg.data)]
        self.match(found, now)

    # ── 추적 ──────────────────────────────────────────────

    def along(self, x, y):
        return x if self.axis == "x" else y

    def predicted(self, track):
        # 마지막으로 본 뒤 벨트가 움직인 만큼 벨트 방향 축으로 옮겨 본다.
        if self.belt_d is None or track.belt_d is None:
            return track.x, track.y
        shift = self.px_per_mm * (self.belt_d - track.belt_d)
        if self.axis == "x":
            return track.x + shift, track.y
        return track.x, track.y + shift

    def match(self, found, now):
        pairs = []
        for i, (color, x, y) in enumerate(found):
            for track in self.tracks.values():
                px, py = self.predicted(track)
                cost = ((px - x) ** 2 + (py - y) ** 2) ** 0.5
                if color != track.color:
                    # 색 이름이 한두 프레임 흔들려도 같은 블럭으로 잇되, 같은 색을 먼저 고른다.
                    cost += self.match_px / 3
                if cost < self.match_px:
                    pairs.append((cost, i, track.id))
        pairs.sort()
        used_found, used_track = set(), set()
        for _cost, i, track_id in pairs:
            if i in used_found or track_id in used_track:
                continue
            used_found.add(i)
            used_track.add(track_id)
            color, x, y = found[i]
            self.tracks[track_id].update(color, x, y, now, self.belt_d)
        for i, (color, x, y) in enumerate(found):
            if i not in used_found:
                self.tracks[self.next_id] = Track(self.next_id, color, x, y, now, self.belt_d)
                self.next_id += 1
        for track_id in [t.id for t in self.tracks.values() if now - t.seen > self.lost_sec]:
            track = self.tracks.pop(track_id)
            self.get_logger().info("블럭 #%d %s 사라짐" % (track.id, track.color))

    def remaining(self, a):
        # 중앙까지 남은 px. 카메라 쪽으로 오는 방향이 +다. 음수면 중앙을 지나쳤다.
        travel = 1 if self.px_per_mm * self.camera_dir > 0 else -1
        return (self.along(*self.center) - a) * travel

    def clusters(self):
        tracks = list(self.tracks.values())
        groups = []
        for track in tracks:
            px, py = self.predicted(track)
            near = [g for g in groups
                    if any(((px - qx) ** 2 + (py - qy) ** 2) ** 0.5 < self.cluster_gap_px
                           for _t, qx, qy in g)]
            merged = [(track, px, py)]
            for g in near:
                merged += g
                groups.remove(g)
            groups.append(merged)
        return groups

    def cluster_center(self, group):
        # 덩어리 양 끝의 가운데. 블럭 수가 아니라 덩어리 전체가 중앙에 오게 한다.
        values = [self.along(px, py) for _t, px, py in group]
        return (min(values) + max(values)) / 2

    def lead_cluster(self):
        groups = self.clusters()
        if not groups:
            return None
        # 카메라 쪽 끝에 가장 가까운(남은 거리가 가장 작은) 덩어리다.
        return min(groups, key=lambda g: self.remaining(self.cluster_center(g)))

    # ── 상태 ──────────────────────────────────────────────

    def camera_silent(self, now=None):
        return (time.time() if now is None else now) - self.last_blocks > self.camera_silent_sec

    def set_auto(self, on):
        if not on:
            self.pending_auto = False
        if on and self.state == "manual":
            if self.camera_silent():
                self.tracks = {}
                self.get_logger().warn("카메라 /blocks 줄이 안 와서 자동을 켜지 않는다. 런치 로그에서 카메라 오류를 보고,"
                                       " 줄이 다시 오면 a로 켠다")
                self.report(force=True)
                return
            self.get_logger().info("자동 시작")
            self.enter("align" if self.lead_in_zone() else "feed")
        elif not on and self.state != "manual":
            self.send_speed(0)
            self.get_logger().info("자동 끝, 벨트 정지")
            self.enter("manual")

    def lead_in_zone(self):
        lead = self.lead_cluster()
        return lead is not None and self.remaining(self.cluster_center(lead)) <= self.approach_px

    def send_speed(self, value):
        self.want_speed = value
        self.last_speed_send = time.time()
        self.speed_pub.publish(Int32(data=value))

    def keep_speed(self, now):
        # 벨트 노드가 받아들인 속도가 원하는 값과 다르면 1초마다 다시 보낸다. 시작 직후 연결 전에 보낸
        # 명령은 사라지고, Alarm이던 벨트는 원점 복귀 뒤에야 받는다.
        if self.want_speed is None or self.belt_speed == self.want_speed:
            return
        if now - self.last_speed_send >= 1.0:
            self.send_speed(self.want_speed)

    def enter(self, state):
        self.state = state
        if state == "feed":
            self.feed_since = time.time()
            self.send_speed(self.camera_dir * self.feed_speed)
        elif state == "manual":
            self.want_speed = None
        elif state == "align":
            self.send_speed(0)
            self.align_tries = 0
            self.align_wait_since = None
            self.align_prev = None      # (보낸 이동 앞의 남은 px, 보낸 mm)
            self.align_gain = None      # 이번 정렬에서 잰 px/mm(크기)
        elif state == "hold":
            self.empty_since = None
            # 지금 세운 덩어리의 블럭만 기억한다. 뒤에서 범위 안에 들어온 블럭은 여기 넣지 않는다.
            lead = self.lead_cluster()
            self.hold_ids = {t.id for t, _x, _y in lead} if lead else set()
            self.last_targets = None
            self.last_target_key = None
            # 들어오자마자 블럭을 세어 "hold 0"이 잠깐 나가지 않게 한다. 그 안에서 report한다.
            self.step_hold(time.time())
            return
        self.report(force=True)

    def tick(self):
        now = time.time()
        if self.pending_auto and self.belt_d is not None and not self.camera_silent(now):
            self.pending_auto = False
            self.set_auto(True)
        if self.state != "manual":
            self.keep_speed(now)
            if self.arm_pause(now):
                self.report()
                return
            if self.camera_wait(now):
                self.report()
                return
        if self.state == "feed":
            if self.tracks:
                self.feed_since = now
            if self.lead_in_zone():
                self.enter("align")
            elif now - self.feed_since > self.feed_timeout_sec:
                self.get_logger().warn("%.0f초 동안 블럭이 안 보여 벨트를 세운다. a로 다시 켠다" % self.feed_timeout_sec)
                self.send_speed(0)
                self.enter("manual")
        elif self.state == "align":
            self.step_align(now)
        elif self.state == "hold":
            self.step_hold(now)
        self.report()

    def arm_pause(self, now):
        """팔이 이 라인 앞에서 일하는 중이거나 막 끝났으면 벨트를 세우고 판단을 미룬다. 미루는 중이면 True."""
        busy = self.arm_busy and now - self.arm_busy_at <= self.arm_busy_fresh_sec
        if busy:
            if not self.paused:
                self.paused = True
                if self.want_speed:
                    self.send_speed(0)
                self.get_logger().info("팔 작업 중이라 라인을 멈춘다(%s)" % self.state)
                self.report(force=True)
            self.resume_at = None
            return True
        if not self.paused:
            return False
        if self.resume_at is None:
            self.resume_at = now + self.arm_clear_sec
        if now < self.resume_at:
            return True
        self.paused = False
        self.resume_at = None
        # 팔과 들고 간 부품이 남긴 추적을 버리고 새로 본다. 세웠던 부품을 집어 갔으면 hold가 비어 다음 부품으로 간다.
        self.tracks = {}
        self.get_logger().info("팔 작업이 끝나 라인을 다시 본다(%s)" % self.state)
        if self.state in ("feed", "align"):
            self.enter(self.state)
        else:
            self.report(force=True)
        return False

    def camera_wait(self, now):
        """카메라 줄이 끊긴 동안 벨트를 세우고 판단을 미룬다. 미루는 중이면 True."""
        if not self.camera_silent(now):
            if self.camera_gap_since is None:
                return False
            gap = now - self.camera_gap_since
            self.camera_gap_since = None
            self.get_logger().info("카메라 줄이 다시 온다(%.1f초 끊김). 하던 일을 잇는다(%s)" % (gap, self.state))
            if self.state in ("feed", "align"):
                self.enter(self.state)
            else:
                self.report(force=True)
            return False
        if self.camera_gap_since is None:
            self.camera_gap_since = now
            if self.want_speed:
                self.send_speed(0)
            self.get_logger().warn("카메라 줄이 %.1f초째 안 와서 벨트를 세우고 기다린다(%s)"
                                   % (now - self.last_blocks, self.state))
            self.report(force=True)
        elif now - self.camera_gap_since > self.camera_give_up_sec:
            self.get_logger().error("카메라 줄이 %.0f초 넘게 안 와서 자동을 끈다. 런치 로그에서 카메라 오류를 보고,"
                                    " 줄이 다시 오면 a로 켠다" % self.camera_give_up_sec)
            self.camera_gap_since = None
            self.tracks = {}
            self.send_speed(0)
            self.enter("manual")
        return True

    def settled_center(self, group, since):
        """since 뒤에 벨트가 선 채로 본 검출의 가운데값으로 잰 덩어리 중심. 검출이 모자라면 (None, 모은 수)."""
        values, counts = [], []
        for track, _px, _py in group:
            seen = [self.along(x, y) for t, x, y, d in track.hist
                    if t >= since and (d is None or self.belt_d is None or abs(d - self.belt_d) < 0.05)]
            counts.append(len(seen))
            if seen:
                values.append(statistics.median(seen))
        n = min(counts) if counts else 0
        if not values or len(values) < len(group):
            return None, n
        return (min(values) + max(values)) / 2, n

    def step_align(self, now):
        # 벨트가 다 서고 settle_sec 지난 뒤의 검출 align_samples장의 가운데값으로 잰다.
        if self.belt_moving:
            self.align_wait_since = None
            return
        if self.align_wait_since is None:
            self.align_wait_since = now
            return
        start = self.align_wait_since + self.settle_sec
        if now < start or self.last_blocks < start:
            return
        lead = self.lead_cluster()
        if lead is None:
            self.get_logger().warn("정렬할 블럭이 사라졌다. 다시 공급한다")
            self.enter("feed")
            return
        center, n = self.settled_center(lead, start)
        if center is None or (n < self.align_samples and now < start + self.align_sample_sec):
            return
        rem = self.remaining(center)
        gain = abs(self.px_per_mm)
        if self.align_prev is not None:
            # 앞서 보낸 이동에 실제로 움직인 px로 px/mm를 다시 잰다. 터무니없으면(절반~1.5배 밖) 쓰지 않는다.
            prev_rem, prev_mm = self.align_prev
            if abs(prev_mm) >= 1.0:
                seen_gain = (prev_rem - rem) / (abs(prev_mm) * (1 if prev_rem > 0 else -1))
                if 0.5 * gain <= seen_gain <= 1.5 * gain:
                    self.align_gain = seen_gain
        if self.align_gain is not None:
            gain = self.align_gain
        if abs(rem) <= self.tolerance_px:
            self.get_logger().info("정렬 끝: 중심 %s %.1f px (목표 %.0f, 차이 %+.1f px, 검출 %d장)" % (
                self.axis, center, self.along(*self.center), -rem, n))
            self.enter("hold")
            return
        if self.align_tries >= self.max_align:
            self.get_logger().warn("%d번 맞춰도 %.1f px 남았다. 이 자리에서 세운다" % (self.align_tries, rem))
            self.enter("hold")
            return
        # 남은 px만큼 카메라 쪽으로 옮긴다. 음수면 지나친 것이라 반대로 되돌린다.
        mm = self.camera_dir * rem / gain
        self.align_tries += 1
        self.align_wait_since = None
        self.align_prev = (rem, mm)
        self.move_pub.publish(Float32(data=float(mm)))
        self.get_logger().info("정렬 %d: %.1f px → 벨트 %.1f mm (%.2f px/mm, 검출 %d장)" % (
            self.align_tries, rem, mm, gain, n))

    def step_hold(self, now):
        here = [self.tracks[i] for i in self.hold_ids if i in self.tracks]
        ids = {t.id for t in here}
        for gone in self.hold_ids - ids:
            self.get_logger().info("블럭 #%d 치워짐" % gone)
        self.hold_ids = ids
        targets = [{"id": t.id, "color": t.color, "x": int(t.x), "y": int(t.y)}
                   for t in sorted(here, key=lambda t: t.id)]
        self.last_targets = json.dumps(targets)
        # 좌표는 매 프레임 1 px씩 흔들린다. 구성(ID·색)이 바뀔 때만 바로 내고, 좌표는 1초마다 갱신한다.
        key = [(t["id"], t["color"]) for t in targets]
        if key != self.last_target_key:
            self.last_target_key = key
            self.report(force=True)
        if here:
            self.empty_since = None
            return
        # 하나를 치워도 남은 게 있으면 위에서 돌아간다. 다 치우고 clear_sec 지나면 다음 덩어리로.
        if self.empty_since is None:
            self.empty_since = now
        elif now - self.empty_since >= self.clear_sec:
            if self.lead_in_zone():
                # 뒤 덩어리가 이미 범위 안 가까이 와 있다. 공급 없이 바로 중앙에 맞춘다.
                self.get_logger().info("세운 덩어리를 다 치웠다. 범위 안 다음 덩어리를 맞춘다")
                self.enter("align")
            else:
                self.get_logger().info("세운 덩어리를 다 치웠다. 다음 블럭을 받는다")
                self.enter("feed")

    def report(self, force=False):
        now = time.time()
        if not force and now - self.last_report < 1.0:
            return
        self.last_report = now
        text = self.state
        if self.state == "hold":
            text = "hold %d" % len(self.hold_ids)
            if self.last_targets:
                self.targets_pub.publish(String(data=self.last_targets))
        if self.paused:
            text += " (팔 작업 대기)"
        if self.camera_silent(now):
            text += " (카메라 끊김)"
        self.state_pub.publish(String(data=text))


def main():
    rclpy.init()
    node = LineController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # Ctrl+C가 발행 콜백 도중에 오면 이미 닫힌 context로 발행하다 오류가 난다.
        if rclpy.ok():
            raise
    finally:
        # 터미널 Ctrl+C는 노드에 한 번, launch를 거쳐 한 번 더 온다. 정리 중에는 받지 않는다.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
