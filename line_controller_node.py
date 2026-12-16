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
# 다 보일 때까지 다가가기 (align_on: lead)
#   부품은 영역 끝(view_enter)에서 들어와 한동안 일부만 보인다. 보이는 부분의 가운데는 실제 부품보다 덜 움직여서, 그때부터
#   가운데로 맞추면 벨트를 조금씩 여러 번(25 → 16 → 7 → 2 mm) 끊어 옮겼다(2026-12-10 현장, 영역 세로 83 px에 부품 70~80 px).
#   그래서 덩어리가 들어오는 쪽 영역 끝에 걸려 있는 동안(둘레 사각형 bx·by·w·h로 본다)은 서지 않고 공급을 이어 간다.
#   다 들어온 뒤에 가운데가 approach_px 안에 오면 서고, 정렬은 예전처럼 가운데를 center에 맞춘다. 그래서 서는 자리는
#   가운데 기준(center_y 193) 그대로이고, 그 자리에서 가르친 집는 자세(pick_cyl, pick_4_tank)를 다시 가르칠 필요가 없다.
#   앞 끝이 반대쪽 영역 끝(view_exit) 가까이 오면, 다 들어오지 않았어도 선다(영역보다 긴 부품이 롤러까지 가지 않게).
#   카메라 줄에 bx·by가 없으면 예전처럼 가운데가 approach_px 안에 오면 선다.
#
# 롤러 검사 (roller_inspect: true, line1)
#   벨트가 롤러를 돌리니, 롤러 위 원기둥을 검사하려면 벨트가 움직여야 하고 부품을 집으려면 서야 한다. 벨트를 쓸데없이
#   세우지 않게(2026-12-10 Lee) 두 일을 같은 움직임으로 한다.
#   - 롤러 위 원기둥(cell_state.roller_occupied)이 생기면 검사를 시작한다. 그때부터 벨트 위치 D가 닿은 가장 큰 값과
#     가장 작은 값의 차이가 rev_mm(벨트 113.1 mm = 원기둥 한 바퀴) + rev_margin_mm가 되면 한 바퀴를 다 본 것이다.
#     앞으로 간 뒤 뒤로 오면 겹친 만큼은 새 각도가 아니라서 그냥 더하지 않는다. 중간에 서도 선 자리부터 잇는다.
#   - 검사 중에는 부품이 없어도 공급을 이어 돌린다(공급 시간 제한을 쓰지 않는다). 부품이 오면 그때만 서서 집게 한다.
#   - line/reverse(True)가 오면(정렬 자리에 선 원기둥을 롤러가 차서 못 집음, arm_cmd.py sort loop) 벨트를 뒤로 돌려
#     한 바퀴를 채운다. 뒤로 가면 부품이 롤러에서 멀어져 안전하다. 다 채우거나 reverse_max_mm를 가면 다시 공급한다.
#     기다리던 원기둥은 같이 뒤로 갔다가 다시 정렬 자리에 온다.
#   - 사진으로 확인(photo_check: true): 벨트 거리를 채워도, 사진 모으기(inspect_record.py)가 낸 line/inspect_photos가
#     이 검사(run)의 둘레를 빈 각도 없이 다 찍었다(complete)고 해야 끝낸다. 카메라가 멈추거나 팔이 가려 사진 없이 지나간
#     각도가 있으면 한 바퀴(rev_mm) 더 가는 동안 이어 돈다. 그래도 못 채우면 끝내고 판정이 그 빈 곳을 보고 모름을 낸다.
#     사진 모으기가 photo_fresh_sec 넘게 아무것도 내지 않으면(inspect:=true로 안 띄움) 예전처럼 벨트 거리로만 끝낸다.
#   - line/reinspect(True)가 오면(판정이 모름, arm_cmd.py sort loop) 검사 번호를 새로 매겨 한 바퀴를 처음부터 다시 본다.
#   - 진행은 line/inspect(JSON)로 낸다: active, done, run(검사 번호), range_mm, need_mm, reversing, photo_wait.
#
# 앞뒤 촬영 (sweep_inspect: true, line2 패널 불량 사진, 2026-12-15 Lee)
#   링 조명이 비친 띠는 화면에서 늘 같은 자리에 있다. 정렬이 끝나면 벨트를 공급 반대쪽으로 S, 앞으로 2S, 다시 반대쪽으로 S
#   움직여(속도 sweep_speed) 띠가 패널 면 전체를 지나가게 하고, 처음 자리로 돌아오면 다시 정렬해 선다(hold, 팔이 집는다).
#   S = (패널 길이 px + 띠 폭 sweep_ring_px) / |px_per_mm| / 2 + sweep_margin_mm, 상한 sweep_max_mm. 패널 길이는 카메라 줄의
#   둘레 사각형(bx·w 또는 by·h)으로 재고, 없으면 sweep_len_px로 둔다. 한 부품은 한 번만 찍는다(세운 부품이 치워지면 다음 부품).
#   구간마다 벨트 위치 D로 목표를 넘었는지 보고, 정해진 시간 안에 못 가면(벨트가 안 돎) 그만 찍고 정렬로 간다.
#   처음 되돌아가는 구간은 패널의 그쪽 끝이 화면 경계(sweep_back_edge_px)를 넘지 않는 데까지만 간다(2026-12-16 Lee: 되돌아갈 때
#   패널이 벨트 끝을 넘어갔다). 출발할 때 거리로 줄이고, 가는 중에도 카메라가 본 끝이 경계를 넘으면 그 구간을 끝낸다.
#   진행은 line/inspect(JSON)로 낸다: active, done, run(촬영 번호), kind "sweep", leg(구간 0~2), half_mm.
#   inspect_record.py(런치가 띄움. 평소 state/panel_live, sweep_save면 dataset/sweep)가 이것을 보고 사진을 벨트 위치와 함께
#   찍는다. sort loop의 line2가 그 사진으로 판정한다(panel_judge.py). 롤러 검사와 같이 켜지 않는다.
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

import cell_state
import part_shapes

BLOCK_RE = re.compile(r"([A-Z]+)@(-?\d+),(-?\d+)")
SPEED_MM_S = 0.4    # 벨트 속도 1(0~100)에 mm/s. feed_speed 30이면 12 mm/s(config/line.yaml)


class Track:
    def __init__(self, track_id, color, x, y, now, belt_d, ext=None):
        self.id = track_id
        self.color = color
        self.x = x
        self.y = y
        self.seen = now
        self.belt_d = belt_d
        self.ext = ext          # 벨트 방향 축의 둘레 사각형 (낮은 끝, 높은 끝) px. 모르면 None
        self.hist = deque([(now, x, y, belt_d)], maxlen=40)   # 최근 검출 (시각, x, y, 그때 벨트 D)

    def update(self, color, x, y, now, belt_d, ext=None):
        self.color, self.x, self.y, self.seen, self.belt_d, self.ext = color, x, y, now, belt_d, ext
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
        # 다가가는 법: center(가운데가 approach_px 안이면 섬) 또는 lead(다 보일 때까지 공급, 위 머리 주석). 서는 자리는 둘 다 center다
        self.align_on = str(p("align_on", "center"))
        if self.align_on not in ("center", "lead"):
            raise ValueError("align_on은 center 또는 lead다: %r" % (self.align_on,))
        self.view_enter = float(p("view_enter", 0.0))   # 부품이 들어오는 쪽 영역 끝(벨트 방향 축 px)
        self.view_exit = float(p("view_exit", 0.0))     # 반대쪽(롤러 쪽) 영역 끝
        self.lead_warned = False
        # 롤러 검사(위 머리 주석)
        self.roller_inspect = bool(p("roller_inspect", False))
        self.rev_mm = float(p("rev_mm", 113.1))
        self.rev_margin_mm = float(p("rev_margin_mm", 10.0))
        self.reverse_max_mm = float(p("reverse_max_mm", 160.0))
        self.state_path = str(p("state_path", "")) or None
        self.roller_occ = None          # 마지막으로 읽은 roller_occupied(None이면 아직 안 읽음)
        self.roller_read_at = 0.0
        self.insp = None                # 검사 중이면 {"run", "d_min", "d_max", "done"}
        self.insp_run = 0               # 검사 번호. 원기둥이 올라오거나 다시 볼 때마다 하나씩 는다
        self.reverse_req = False
        self.reverse_from = None
        # 사진으로 확인(위 머리 주석). photo_max_gap_deg는 inspect_record.py가 쓴다(런치가 넘긴다)
        self.photo_check = bool(p("photo_check", False))
        self.photo_fresh_sec = float(p("photo_fresh_sec", 3.0))
        self.photo_max_gap_deg = float(p("photo_max_gap_deg", 20.0))
        self.photos = None              # 마지막 line/inspect_photos
        self.photos_at = 0.0
        self.photo_silent_warned = False
        # 앞뒤 촬영(위 머리 주석)
        self.sweep_inspect = bool(p("sweep_inspect", False))
        if self.sweep_inspect and self.roller_inspect:
            self.get_logger().warn("roller_inspect와 sweep_inspect를 같이 켰다. 롤러 검사만 한다")
            self.sweep_inspect = False
        self.sweep_ring_px = float(p("sweep_ring_px", 30.0))     # 링 반사 띠의 벨트 방향 폭(px)
        self.sweep_len_px = float(p("sweep_len_px", 80.0))       # 패널 길이를 못 잴 때 쓰는 값(px)
        self.sweep_margin_mm = float(p("sweep_margin_mm", 5.0))
        self.sweep_max_mm = float(p("sweep_max_mm", 50.0))       # 한쪽으로 가는 거리 상한(영역·벨트 끝)
        self.sweep_speed = abs(int(p("sweep_speed", 20)))        # 0~100. 20이면 8 mm/s
        # 처음 되돌아가는 구간에서 패널의 그쪽 끝이 넘지 않을 화면 px(벨트 방향). 0이면 쓰지 않는다.
        # 2026-12-16 Lee: 되돌아갈 때 패널이 벨트 끝을 넘어갔다(그쪽 벨트 끝은 cam2 화면 밖이다)
        self.sweep_back_edge_px = float(p("sweep_back_edge_px", 0.0))
        p("sweep_save", False)          # 사진을 dataset/sweep에 모을지. 런치(launch/line_parts.py)가 쓴다
        self.sweep = None               # 찍는 중이거나 찍은 부품이 서 있으면 {"run", "legs", "i", …}
        self.sweep_run = 0
        self.swept = False              # 지금 세운 부품을 앞뒤로 찍었는가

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
        self.inspect_pub = self.create_publisher(String, "line/inspect", 10)
        self.create_subscription(String, "blocks", self.on_blocks, 10)
        self.create_subscription(Float32, "conveyor/position", self.on_position, 10)
        self.create_subscription(Bool, "conveyor/moving", self.on_moving, 10)
        self.create_subscription(Int32, "conveyor/state", self.on_belt_speed, 10)
        self.create_subscription(Bool, "line/auto", self.on_auto, 10)
        self.create_subscription(Bool, "line/arm_busy", self.on_arm_busy, 10)
        self.create_subscription(Bool, "line/reverse", self.on_reverse, 10)
        self.create_subscription(Bool, "line/reinspect", self.on_reinspect, 10)
        self.create_subscription(String, "line/inspect_photos", self.on_photos, 10)
        self.create_timer(0.05, self.tick)
        self.get_logger().info(
            "라인 제어: 축 %s, %.2f px/mm, 중앙 (%.0f, %.0f), 카메라 쪽 D%s, %s"
            % (self.axis, self.px_per_mm, self.center[0], self.center[1],
               "-" if self.camera_dir < 0 else "+",
               "다 보일 때까지 다가가 가운데를 세움(영역 %s %.0f~%.0f)" % (self.axis, self.view_exit, self.view_enter)
               if self.align_on == "lead" else "가운데를 세움"))

    # ── 입력 ──────────────────────────────────────────────

    def on_position(self, msg):
        self.belt_d = msg.data

    def on_moving(self, msg):
        self.belt_moving = msg.data

    def on_belt_speed(self, msg):
        self.belt_speed = msg.data

    def on_auto(self, msg):
        self.set_auto(msg.data)

    def on_reverse(self, msg):
        self.reverse_req = bool(msg.data)

    def on_reinspect(self, msg):
        if not msg.data:
            return
        if self.insp is None:
            self.get_logger().warn("다시 보라는 요청이 왔지만 롤러에 원기둥이 없다")
            return
        self.start_inspection("판정이 모름이라 롤러 원기둥을 한 바퀴 다시 본다")
        if self.state == "manual":
            self.get_logger().warn("라인이 수동이라 벨트가 서 있다. a로 켜야 원기둥이 돈다")

    def on_photos(self, msg):
        try:
            self.photos = json.loads(msg.data)
        except ValueError:
            return
        self.photos_at = time.time()
        self.photo_silent_warned = False

    def on_arm_busy(self, msg):
        self.arm_busy = bool(msg.data)
        self.arm_busy_at = time.time()

    def on_blocks(self, msg):
        now = time.time()
        self.last_blocks = now
        if self.align_on == "lead" or self.sweep_inspect:
            found = self.edge_points(msg.data)     # 앞뒤 촬영도 둘레 사각형으로 패널 길이를 잰다
        else:
            found = [(c, float(x), float(y)) for c, x, y in BLOCK_RE.findall(msg.data)]
        self.match(found, now)

    def travel(self):
        """공급할 때 부품이 벨트 방향 축에서 움직이는 쪽(+1이면 값이 커진다)."""
        return 1 if self.px_per_mm * self.camera_dir > 0 else -1

    def edge_points(self, text):
        """물건마다 (이름, x, y, 벨트 방향 둘레 사각형 (낮은 끝, 높은 끝))를 낸다. x, y는 가운데다.
        둘레 사각형(bx·by·w·h)이 없으면 끝은 None이다."""
        out = []
        for o in part_shapes.parse(text):
            sh = o["shape"]
            ext = None
            if self.axis == "y" and "by" in sh and "h" in sh:
                ext = (sh["by"], sh["by"] + sh["h"] - 1)
            elif self.axis == "x" and "bx" in sh and "w" in sh:
                ext = (sh["bx"], sh["bx"] + sh["w"] - 1)
            elif not self.lead_warned:
                self.lead_warned = True
                self.get_logger().warn("카메라 줄에 둘레 사각형(bx·by)이 없어 예전처럼 가운데로 다가간다. 카메라 스크립트를 본다")
            out.append((o["name"], float(o["u"]), float(o["v"]), ext))
        return out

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
        for i, f in enumerate(found):
            color, x, y = f[0], f[1], f[2]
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
            f = found[i]
            self.tracks[track_id].update(f[0], f[1], f[2], now, self.belt_d, f[3] if len(f) > 3 else None)
        for i, f in enumerate(found):
            if i not in used_found:
                self.tracks[self.next_id] = Track(self.next_id, f[0], f[1], f[2], now, self.belt_d,
                                                  f[3] if len(f) > 3 else None)
                self.next_id += 1
        for track_id in [t.id for t in self.tracks.values() if now - t.seen > self.lost_sec]:
            track = self.tracks.pop(track_id)
            self.get_logger().info("블럭 #%d %s 사라짐" % (track.id, track.color))

    def remaining(self, a):
        # 중앙까지 남은 px. 카메라 쪽으로 오는 방향이 +다. 음수면 중앙을 지나쳤다.
        travel = 1 if self.px_per_mm * self.camera_dir > 0 else -1
        return (self.target() - a) * travel

    def target(self):
        """세울 자리(벨트 방향 축 px): center의 그 축 값."""
        return self.along(*self.center)

    def group_value(self, values):
        """덩어리 블럭들의 벨트 방향 값 하나: 양 끝의 가운데."""
        return (min(values) + max(values)) / 2

    def cluster_extent(self, group):
        """덩어리의 벨트 방향 둘레 (낮은 끝, 높은 끝), 지금 벨트 위치로 옮겨 본 값. 하나라도 모르면 None."""
        lo = hi = None
        for track, _px, _py in group:
            if track.ext is None:
                return None
            shift = 0.0
            if self.belt_d is not None and track.belt_d is not None:
                shift = self.px_per_mm * (self.belt_d - track.belt_d)
            a, b = track.ext[0] + shift, track.ext[1] + shift
            lo = a if lo is None else min(lo, a)
            hi = b if hi is None else max(hi, b)
        return lo, hi

    def still_entering(self, ext):
        """덩어리가 들어오는 쪽 영역 끝에 아직 걸려 있으면(일부만 보임) True."""
        lo, hi = ext
        return hi >= self.view_enter - 1 if self.travel() < 0 else lo <= self.view_enter + 1

    def near_exit(self, ext):
        """앞 끝이 반대쪽(롤러 쪽) 영역 끝 가까이 왔으면 True."""
        lo, hi = ext
        return lo <= self.view_exit + 2 if self.travel() < 0 else hi >= self.view_exit - 2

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
        return self.group_value([self.along(px, py) for _t, px, py in group])

    def lead_cluster(self):
        groups = self.clusters()
        if not groups:
            return None
        # 카메라 쪽 끝에 가장 가까운(남은 거리가 가장 작은) 덩어리다.
        return min(groups, key=lambda g: self.remaining(self.cluster_center(g)))

    # ── 상태 ──────────────────────────────────────────────

    def camera_silent(self, now=None):
        return (time.time() if now is None else now) - self.last_blocks > self.camera_silent_sec

    def feed_timed_out(self, now):
        """공급 중 부품이 feed_timeout_sec 넘게 안 보였다. 0 이하면 시간 제한 없이 계속 공급한다(2026-12-16 line2:
        arm2가 패널을 놓기 전에 30초가 지나 line2가 스스로 멈췄다). 롤러 검사 중에는 보지 않는다."""
        return (self.feed_timeout_sec > 0 and now - self.feed_since > self.feed_timeout_sec
                and not self.inspecting())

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
        if lead is None:
            return False
        if self.align_on == "lead":
            ext = self.cluster_extent(lead)
            if ext is not None:
                if self.near_exit(ext):
                    return True             # 영역보다 길어도 롤러 쪽 끝에 오면 선다
                if self.still_entering(ext):
                    return False            # 일부만 보이는 동안은 가운데를 믿지 않고 이어 공급한다
        return self.remaining(self.cluster_center(lead)) <= self.approach_px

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
            self.swept, self.sweep = False, None   # 새 부품을 받는다
            self.send_speed(self.camera_dir * self.feed_speed)
        elif state == "manual":
            self.want_speed = None
            self.reverse_from = None
            self.swept, self.sweep = False, None
        elif state == "sweep":
            # 처음이든, 팔 작업·카메라 끊김 뒤 잇는 것이든 지금 구간의 목표로 다시 출발한다
            self.start_leg(time.time())
        elif state == "reverse":
            self.reverse_req = False
            if self.reverse_from is None:
                self.reverse_from = self.belt_d
            self.send_speed(-self.camera_dir * self.feed_speed)
            insp = self.insp or {}
            have = (insp.get("d_max") or 0.0) - (insp.get("d_min") or 0.0)
            self.get_logger().info("롤러 검사가 남아(%.0f/%.0f mm) 벨트를 뒤로 돌린다. 부품은 롤러에서 멀어진다"
                                   % (have, self.rev_mm + self.rev_margin_mm))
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
        if self.roller_inspect:
            self.watch_roller(now)
            self.track_inspection(now)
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
            elif self.feed_timed_out(now):
                self.get_logger().warn("%.0f초 동안 블럭이 안 보여 벨트를 세운다. a로 다시 켠다" % self.feed_timeout_sec)
                self.send_speed(0)
                self.enter("manual")
        elif self.state == "align":
            self.step_align(now)
        elif self.state == "sweep":
            self.step_sweep(now)
        elif self.state == "hold":
            if self.reverse_req and self.inspecting():
                self.enter("reverse")
            else:
                self.step_hold(now)
        elif self.state == "reverse":
            self.step_reverse(now)
        self.report()

    # ── 롤러 검사 ─────────────────────────────────────────

    def inspecting(self):
        """롤러 위 원기둥을 아직 한 바퀴 다 보지 못했으면 True."""
        return self.insp is not None and not self.insp["done"]

    def watch_roller(self, now):
        """cell_state의 roller_occupied를 0.5초마다 읽어, 원기둥이 올라오면 검사를 시작하고 비면 끝낸다."""
        if now - self.roller_read_at < 0.5:
            return
        self.roller_read_at = now
        occ = cell_state.load(self.state_path)["roller_occupied"]
        if occ == self.roller_occ:
            return
        self.roller_occ = occ
        if occ:
            self.start_inspection("롤러에 원기둥이 있다")
            return
        if self.insp is not None:
            self.get_logger().info("롤러가 비었다. 검사를 끝낸다")
        self.insp = None
        self.report(force=True)

    def start_inspection(self, why):
        """검사 번호를 새로 매기고 지금 벨트 자리부터 한 바퀴를 센다."""
        self.insp_run += 1
        self.insp = {"run": self.insp_run, "d_min": self.belt_d, "d_max": self.belt_d, "done": False,
                     "photo_wait": False}
        self.get_logger().info("%s. 벨트가 %.0f mm(한 바퀴 + 여유) 돌 때까지 검사한다(검사 %d)"
                               % (why, self.rev_mm + self.rev_margin_mm, self.insp_run))
        self.report(force=True)

    def photos_ready(self, now):
        """이 검사의 사진이 둘레를 다 찍었는가. (예/아니오, 아니면 까닭). 사진 모으기가 없으면 예(벨트 거리로만)."""
        if not self.photo_check:
            return True, ""
        if self.photos is None or now - self.photos_at > self.photo_fresh_sec:
            if not self.photo_silent_warned:
                self.photo_silent_warned = True
                self.get_logger().warn("검사 사진 상태(line/inspect_photos)가 %.0f초 넘게 안 온다. 셀을 inspect:=true로"
                                       " 띄웠는지 본다. 벨트 거리로만 검사를 끝낸다" % self.photo_fresh_sec)
            return True, ""
        ph = self.photos
        if ph.get("run") != self.insp["run"]:
            return False, "이 검사(%d)의 사진이 아직 없다" % self.insp["run"]
        if not ph.get("complete"):
            return False, "%d장, 둘레에 %.0f° 빈 곳이 있다" % (ph.get("frames", 0), ph.get("max_gap_deg", 360.0))
        return True, ""

    def track_inspection(self, now):
        if not self.inspecting() or self.belt_d is None:
            return
        insp = self.insp
        insp["d_min"] = self.belt_d if insp["d_min"] is None else min(insp["d_min"], self.belt_d)
        insp["d_max"] = self.belt_d if insp["d_max"] is None else max(insp["d_max"], self.belt_d)
        have = insp["d_max"] - insp["d_min"]
        need = self.rev_mm + self.rev_margin_mm
        if have < need:
            return
        ok, why = self.photos_ready(now)
        if not ok and have < need + self.rev_mm:
            if not insp["photo_wait"]:
                insp["photo_wait"] = True
                self.get_logger().info("벨트는 한 바퀴 돌렸지만 사진이 모자라(%s) 더 돌린다" % why)
                self.report(force=True)
            return
        if not ok:
            self.get_logger().warn("벨트를 %.0f mm 돌려도 사진이 모자란(%s) 채로 검사를 끝낸다. 판정이 모름으로 보고 한 번 더 보게 한다"
                                   % (have, why))
        insp["done"] = True
        self.get_logger().info("롤러 위 원기둥을 한 바퀴 다 돌렸다(벨트 %.1f mm, 검사 %d)" % (have, insp["run"]))
        if self.state == "feed":
            self.feed_since = now          # 공급 시간 제한은 지금부터 센다
        self.report(force=True)

    def step_reverse(self, now):
        far = (self.belt_d is not None and self.reverse_from is not None
               and abs(self.belt_d - self.reverse_from) >= self.reverse_max_mm)
        if self.inspecting() and not far:
            return
        self.send_speed(0)
        if far and self.inspecting():
            self.get_logger().warn("벨트를 뒤로 %.0f mm 돌려도 한 바퀴를 못 채웠다. 다시 공급한다" % self.reverse_max_mm)
        else:
            self.get_logger().info("뒤로 돌려 검사를 마쳤다. 다시 공급해 기다리던 부품을 정렬 자리로 가져온다")
        self.reverse_from = None
        # 뒤로 간 부품들의 추적은 화면 밖으로 나가 끊겼다. 새로 본다.
        self.tracks = {}
        self.enter("feed")

    # ── 앞뒤 촬영 ─────────────────────────────────────────

    def aligned(self):
        """정렬이 끝났다. 이 부품을 아직 앞뒤로 찍지 않았으면 찍고, 찍었으면 선다."""
        if self.sweep_inspect and not self.swept and self.belt_d is not None:
            self.start_sweep()
        else:
            self.enter("hold")

    def start_sweep(self):
        lead = self.lead_cluster()
        ext = self.cluster_extent(lead) if lead else None
        length = (ext[1] - ext[0]) if ext else self.sweep_len_px
        half = min((length + self.sweep_ring_px) / abs(self.px_per_mm) / 2.0 + self.sweep_margin_mm,
                   self.sweep_max_mm)
        back = -self.camera_dir          # 처음에는 공급 반대쪽(들어오는 쪽)으로 간다. 벨트 끝에서 먼저 멀어진다
        d0 = self.belt_d
        # 되돌아가는 쪽은 패널 끝이 화면 경계(sweep_back_edge_px)에 닿는 데까지만 간다
        room = self.back_room_px(ext, back)
        back_mm = half if room is None else max(0.0, min(half, room / abs(self.px_per_mm)))
        self.sweep_run += 1
        self.sweep = {"run": self.sweep_run, "d0": d0, "half_mm": half, "back_mm": back_mm, "length_px": length,
                      "back": back, "legs": [d0 + back * back_mm, d0 - back * half, d0], "i": 0, "done": False}
        self.get_logger().info("앞뒤 촬영 %d: 패널 길이 %.0f px%s, 띠 %.0f px → 한쪽 %.1f mm씩(%s, 속도 %d)%s" % (
            self.sweep_run, length, "" if ext else "(못 재서 기본값)", self.sweep_ring_px, half,
            "D%+.1f → D%+.1f → 처음 자리" % (back * back_mm, -back * half), self.sweep_speed,
            "" if back_mm >= half - 1e-9 else ". 되돌아가는 쪽은 패널 끝이 화면 %.0f px를 넘지 않게 %.1f mm만" % (
                self.sweep_back_edge_px, back_mm)))
        self.enter("sweep")

    def back_room_px(self, ext, back):
        """되돌아가는 방향으로 패널 끝이 경계(sweep_back_edge_px)까지 남은 px. 경계를 쓰지 않거나 끝을 모르면 None."""
        if self.sweep_back_edge_px <= 0 or ext is None:
            return None
        if self.px_per_mm * back > 0:                  # 되돌아갈 때 px가 커지는 쪽: 높은 끝이 경계로 간다
            return self.sweep_back_edge_px - ext[1]
        return ext[0] - self.sweep_back_edge_px

    def start_leg(self, now):
        sw = self.sweep
        if sw is None or self.belt_d is None:
            return
        target = sw["legs"][sw["i"]]
        sw["from"] = self.belt_d
        sw["sign"] = 1 if target >= self.belt_d else -1
        sw["leg_t0"] = now
        mm_s = SPEED_MM_S * max(self.sweep_speed, 1)
        sw["leg_limit"] = abs(target - self.belt_d) / mm_s * 2.0 + 5.0
        self.send_speed(sw["sign"] * self.sweep_speed)
        self.report(force=True)

    def step_sweep(self, now):
        sw = self.sweep
        if sw is None:
            self.enter("align")
            return
        if self.belt_d is None:
            return
        target = sw["legs"][sw["i"]]
        over_edge = False
        if sw["i"] == 0:
            # 가는 중에도 본다. 카메라가 본 패널 끝이 경계를 넘었으면 남은 거리가 있어도 이 구간을 끝낸다
            lead = self.lead_cluster()
            room = self.back_room_px(self.cluster_extent(lead) if lead else None, sw.get("back", -self.camera_dir))
            over_edge = room is not None and room < 0
            if over_edge:
                self.get_logger().info("앞뒤 촬영 %d: 패널 끝이 화면 %.0f px를 넘어 되돌아가기를 여기서 끝낸다(D %.1f)"
                                       % (sw["run"], self.sweep_back_edge_px, self.belt_d))
        if over_edge or (target - self.belt_d) * sw["sign"] <= 0:
            sw["i"] += 1
            if sw["i"] >= len(sw["legs"]):
                self.finish_sweep("앞뒤 촬영 %d 끝. 처음 자리로 돌아와 다시 맞춘다" % sw["run"])
            else:
                self.start_leg(now)
            return
        if now - sw["leg_t0"] > sw["leg_limit"]:
            self.finish_sweep("앞뒤 촬영 %d: %.0f초 안에 D %.1f에 못 갔다(지금 %.1f). 벨트가 도는지 본다. 그만 찍고 맞춘다"
                              % (sw["run"], sw["leg_limit"], target, self.belt_d), warn=True)

    def finish_sweep(self, why, warn=False):
        self.send_speed(0)
        self.sweep["done"] = True
        self.swept = True               # 같은 부품을 또 돌지 않는다
        (self.get_logger().warn if warn else self.get_logger().info)(why)
        self.report(force=True)
        self.enter("align")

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
        if self.state in ("feed", "align", "reverse", "sweep"):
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
            if self.state in ("feed", "align", "reverse", "sweep"):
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
        return self.group_value(values), n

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
                self.axis, center, self.target(), -rem, n))
            self.aligned()
            return
        if self.align_tries >= self.max_align:
            self.get_logger().warn("%d번 맞춰도 %.1f px 남았다. 이 자리에서 세운다" % (self.align_tries, rem))
            self.aligned()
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
            self.swept, self.sweep = False, None   # 다음 부품은 새로 앞뒤로 찍는다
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
        if self.insp is not None:
            insp = self.insp
            have = (insp["d_max"] - insp["d_min"]) if insp["d_min"] is not None else 0.0
            need = self.rev_mm + self.rev_margin_mm
            text += " 검사 끝" if insp["done"] else " 검사 %.0f/%.0f mm" % (have, need)
            if insp.get("photo_wait") and not insp["done"]:
                text += " 사진 모자람"
            self.inspect_pub.publish(String(data=json.dumps({
                "active": True, "done": insp["done"], "run": insp.get("run"), "range_mm": round(have, 1),
                "need_mm": need, "reversing": self.state == "reverse", "photo_wait": bool(insp.get("photo_wait"))})))
        elif self.roller_inspect:
            self.inspect_pub.publish(String(data=json.dumps({"active": False, "done": False, "range_mm": 0.0,
                                                             "need_mm": self.rev_mm + self.rev_margin_mm,
                                                             "reversing": False})))
        elif self.sweep_inspect:
            sw = self.sweep
            if sw is not None and self.state == "sweep":
                text += " 촬영 %d/%d (±%.0f mm)" % (sw["i"] + 1, len(sw["legs"]), sw["half_mm"])
            # 사진 도구는 active이고 done이 아닐 때만 찍고, run이 바뀌면 새 폴더에 찍는다
            self.inspect_pub.publish(String(data=json.dumps({
                "active": sw is not None, "done": bool(sw and sw["done"]), "run": sw["run"] if sw else None,
                "kind": "sweep", "leg": sw["i"] if sw else None, "half_mm": round(sw["half_mm"], 1) if sw else None,
                "range_mm": round(abs(self.belt_d - sw["d0"]), 1) if sw and self.belt_d is not None else 0.0})))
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
