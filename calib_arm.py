#!/usr/bin/env python3
# 카메라 픽셀과 팔 좌표를 짝지어 모으고, 픽셀 → 팔 좌표 변환식을 맞춘다(arm_calib.py).
# 팔 조종 키는 arm_teleop.py와 같다. 보정 키만 더했다. 팔 하나와 카메라 하나를 연다.
#
#   python3 calib_arm.py --arm arm1                 # 카메라는 cam1
#   python3 calib_arm.py --arm arm2 --camera cam2
#   python3 calib_arm.py --arm arm1 --new           # 모은 점을 버리고 처음부터
#   python3 calib_arm.py --arm arm2 --detect obj    # 블럭 대신 벨트보다 밝은 물건(흰 머플러 모형 등)
#   python3 calib_arm.py --arm arm2 --detect obj --part cyl   # 부품마다 파일을 나눈다(calib-arm2-cam1-cyl.json)
#   python3 calib_arm.py --arm arm2 --ros           # 포트·카메라를 열지 않고 cell.sh로 띄운 노드를 거친다(ROS 2 환경을 불러온 셸에서)
#                                                   # 카메라는 그 팔 컨트롤러 라인의 카메라다(--camera를 다르게 주면 거절)
#
# 라인(giro_line.sh)과 조종 도구(arm.sh)는 끄고 띄운다. 카메라 포트와 컨트롤러 포트를 같이 쓰기 때문이다.
# OpenMV IDE도 연결을 끊는다. 카메라에는 camera-ros.py(--detect obj면 camera-obj.py)를 올려
# 물건 자리(BLOCKS 줄)를 읽는다.
#
# 점 하나 모으는 순서
#   1. 측정 범위 안에 블럭을 하나만 둔다. 팔은 카메라 화면 밖에 둔다
#   2. m  카메라가 본 블럭 가운데 픽셀을 잡는다. 1초 동안 흔들림 없이 한 개만 보여야 한다
#   3. 팔 끝(흡착컵 가운데)을 블럭 가운데 바로 위로 옮긴다. 블럭을 밀지 않을 만큼 띄운다
#   4. m  팔 좌표를 잡아 2번 픽셀과 짝지어 저장한다
#   화면 네 귀퉁이와 가운데, 그 사이까지 6~9곳에 흩어 모은다. 한 줄로 늘어서면 변환식이 서지 않는다.
# 팔 끝을 먼저 블럭 위에 둔 경우(팔이 블럭을 가려 카메라가 못 본다)
#   1. n  지금 팔 좌표를 먼저 잡는다
#   2. 팔을 위로 올려 카메라 화면 밖으로 치운다. 블럭은 건드리지 않는다
#   3. m  카메라가 본 블럭 픽셀을 잡아 1번 팔 좌표와 짝지어 저장한다
#
# 보정 키
#   m        점 잡기 (처음은 픽셀, 다음은 팔 좌표)     e  잡던 픽셀·팔 좌표 취소, 없으면 마지막 점 지우기
#   n        팔 좌표 먼저 잡기. 다음 m이 픽셀을 잡아 짝짓는다
#   k        보정 결과와 점마다 오차                  o → y  카메라가 본 블럭 위로 팔이 가 본다(확인)
# 팔 조종 키는 arm_teleop.py와 같다(w s a d r f z c + - p b h u q …).
# j로 관절 모드를 켜면 1~6으로 관절을 고르고 w s로 그 관절만 돌린다. 직교 이동이 한계에 걸릴 때 쓴다.
#
# --ros는 컨트롤러 노드에서 팔 상태를, 라인의 /blocks 토픽에서 블럭 자리를 받는다. 카메라 스크립트는 런치의
# detect:=(block|obj)가 고르니 --detect는 무시한다. 벨트 키(, .)는 그 팔 컨트롤러의 D축으로 간다.
# /blocks는 그 팔 컨트롤러 라인의 카메라가 보낸 것이라, 보정 파일 이름의 카메라도 그 라인의 카메라로 정한다.
# --camera를 그와 다르게 주면 다른 카메라의 픽셀이 섞이니 거절한다.
#
# 점과 결과는 m을 누를 때마다 config/calib-<팔>-<카메라>.json에 저장한다. 다시 띄우면 이어서 모은다.
# o는 안전 높이로 올라 → 블럭 위로 옮기고 → 보정 때 팔 끝을 둔 높이로 내려간다. 보정한 범위 밖이면 가지 않는다.

import argparse
import re
import sys
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import serial

import arm_calib as ac
import arm_teleop as at
import devices
import mirobot as mb
from board_script import strip_comments
from term_keys import Terminal

# --detect로 고르는 카메라 스크립트. block은 다섯 색 블럭, obj는 벨트보다 밝은 물건(모양·색 무관)이다.
BOARD_SCRIPTS = {"block": Path(__file__).with_name("camera-ros.py"),
                 "obj": Path(__file__).with_name("camera-obj.py")}
BLOCK_RE = re.compile(r"([A-Z]+)@(-?\d+),(-?\d+)")
# 픽셀을 잡을 때 이 시간(초) 안의 읽기를 모은다. 그 안에서 블럭이 이만큼(px) 넘게 흔들리면 다시 잡는다.
STABLE_SEC = 1.0
STABLE_PX = 3.0
MIN_READS = 3
CALIB_HELP = "m 점 잡기  n 팔 좌표 먼저  e 취소/지우기  k 결과  o→y 블럭 위로 가 보기"


class Blocks:
    """카메라 print() 줄에서 BLOCKS 줄만 골라 최근 읽기를 모은다."""

    def __init__(self, cam, say):
        self.cam = cam
        self.say = say
        self.buf = ""
        self.reads = deque()   # (시각, [(이름, u, v), …])
        self.last_error = 0.0

    def poll(self):
        try:
            text = self.cam.read_stdout()
        except IOError as exc:
            if time.time() - self.last_error > 1.0:
                self.last_error = time.time()
                self.say("카메라 응답 오류: %s" % exc)
            return
        if not text:
            return
        self.buf += text
        *lines, self.buf = self.buf.split("\n")
        now = time.time()
        for line in lines:
            line = line.strip()
            if line.startswith("BLOCKS"):
                self.add(line[len("BLOCKS"):], now)
            elif "Traceback" in line or "Error" in line:
                self.say("카메라: %s" % line)
        self._trim(now)

    def add(self, text, now):
        """BLOCKS 뒤의 글("RED@160,120 …", 블럭이 없으면 "")을 읽어 한 번의 읽기로 넣는다."""
        found = [(n, int(u), int(v)) for n, u, v in BLOCK_RE.findall(text)]
        self.reads.append((now, found))
        self._trim(now)

    def _trim(self, now):
        while self.reads and self.reads[0][0] < now - 5.0:
            self.reads.popleft()

    def latest(self):
        return self.reads[-1][1] if self.reads else None

    def stable(self):
        """(이름, u, v)나 잡지 못한 이유(글)."""
        recent = [f for t, f in self.reads if t >= time.time() - STABLE_SEC]
        if not recent:
            return "카메라 블럭 줄이 1초 넘게 없다. 카메라가 노출을 잡는 중이거나 멈췄다"
        if len(recent[-1]) != 1:
            return "블럭이 %d개 보인다. 측정 범위 안에 하나만 둔다" % len(recent[-1])
        ones = [f[0] for f in recent if len(f) == 1 and f[0][0] == recent[-1][0][0]]
        if len(ones) < MIN_READS:
            return "블럭을 1초 동안 %d번밖에 못 봤다. 잠깐 기다렸다 다시 m" % len(ones)
        us, vs = sorted(o[1] for o in ones), sorted(o[2] for o in ones)
        if us[-1] - us[0] > STABLE_PX or vs[-1] - vs[0] > STABLE_PX:
            return "블럭 자리가 흔들린다(%d, %d px). 팔이 화면에 들어왔거나 블럭이 움직였다" % (
                us[-1] - us[0], vs[-1] - vs[0])
        return ones[-1][0], us[len(us) // 2], vs[len(vs) // 2]


class Calib(at.Teleop):
    def __init__(self, cfg, arms, start, term, blocks, path, camera, points, part=""):
        super().__init__(cfg, arms, start, term, only=True)
        self.blocks = blocks
        self.path = path
        self.camera = camera
        self.part = part
        self.points = points
        self.pixel = None        # 잡아 둔 픽셀 (이름, u, v). 다음 m에서 팔 좌표와 짝짓는다
        self.arm_pose = None     # n으로 먼저 잡은 팔 좌표. 다음 m에서 픽셀과 짝짓는다
        self.move_to = None      # o 뒤에 y를 기다리는 목표 자리

    def fitted(self):
        return ac.summarize(self.points)

    def add_point(self, name, u, v, p):
        self.points.append({"u": u, "v": v, "block": name, "x": p["x"], "y": p["y"], "z": p["z"],
                            "time": datetime.now().astimezone().isoformat(timespec="seconds")})
        ac.save(self.path, self.arm.name, self.camera, self.points, self.part)
        self.term.say("점 %d: 픽셀 (%d, %d) → 팔 X %.2f Y %.2f Z %.2f  저장 %s" % (
            len(self.points), u, v, p["x"], p["y"], p["z"], self.path.name))
        self.show_fit(short=True)

    def mark_arm_first(self):
        """팔 끝이 이미 블럭 위에 있을 때. 팔 좌표를 먼저 잡고, 팔을 치운 뒤 m으로 픽셀을 잡는다."""
        if self.pixel is not None:
            self.term.say("픽셀을 이미 잡았다. 팔 끝을 블럭 위로 옮긴 뒤 m. 취소는 e")
            return
        why = self.ready()
        if why is not None:
            self.term.say(why or "팔이 움직이는 중이다. 멈춘 뒤 n")
            return
        self.arm_pose = dict(self.status["pose"])
        p = self.arm_pose
        self.term.say("팔 좌표 잡음: X %.2f Y %.2f Z %.2f. 블럭을 건드리지 말고 팔을 올려 카메라 화면 밖으로"
                      " 치운 뒤 m. 취소는 e" % (p["x"], p["y"], p["z"]))

    def mark(self):
        if self.arm_pose is not None:
            got = self.blocks.stable()
            if isinstance(got, str):
                self.term.say(got)
                return
            name, u, v = got
            p, self.arm_pose = self.arm_pose, None
            self.add_point(name, u, v, p)
            return
        if self.pixel is None:
            got = self.blocks.stable()
            if isinstance(got, str):
                if self.blocks.latest() == []:
                    got += ". 팔 끝이 블럭을 가리고 있으면 n으로 팔 좌표부터 잡는다"
                self.term.say(got)
                return
            self.pixel = got
            self.term.say("픽셀 잡음: %s (%d, %d). 팔 끝을 블럭 가운데 바로 위로 옮긴 뒤 m. 취소는 e" % got)
            return
        why = self.ready()
        if why is not None:
            self.term.say(why or "팔이 움직이는 중이다. 멈춘 뒤 m")
            return
        name, u, v = self.pixel
        self.pixel = None
        self.add_point(name, u, v, self.status["pose"])

    def erase(self):
        if self.pixel is not None:
            self.pixel = None
            self.term.say("잡던 픽셀 취소")
        elif self.arm_pose is not None:
            self.arm_pose = None
            self.term.say("먼저 잡은 팔 좌표 취소")
        elif self.points:
            gone = self.points.pop()
            ac.save(self.path, self.arm.name, self.camera, self.points, self.part)
            self.term.say("마지막 점 지움: 픽셀 (%d, %d). 남은 점 %d개" % (gone["u"], gone["v"], len(self.points)))
        else:
            self.term.say("지울 점이 없다")

    def show_fit(self, short=False):
        f = self.fitted()
        if f is None:
            self.term.say("점 %d개. 변환식은 %d개부터 맞춘다" % (len(self.points), ac.MIN_FIT_POINTS))
            return
        loo = "-" if f["loo_max_mm"] is None else "%.1f mm" % f["loo_max_mm"]
        self.term.say("보정 %s, 점 %d개: 맞춘 오차 평균 %.1f / 최대 %.1f mm, 한 점 뺀 최대 %s" % (
            f["model"], len(self.points), f["rms_mm"], f["max_mm"], loo))
        if short:
            return
        for i, (p, e) in enumerate(zip(self.points, f["errors_mm"]), 1):
            le = "-" if f["loo_mm"] is None else "%.1f" % f["loo_mm"][i - 1]
            self.term.say("  %d  픽셀 (%3d, %3d)  팔 (%7.2f, %7.2f)  오차 %.1f  한 점 뺀 %s" % (
                i, p["u"], p["v"], p["x"], p["y"], e, le))

    def ask_move(self):
        f = self.fitted()
        if f is None:
            self.term.say("보정 결과가 없다. 점을 %d개 이상 모은다" % ac.MIN_FIT_POINTS)
            return
        if mb.arm_setting(self.cfg, self.arm.name, "safe_z_mm") is None:
            self.term.say("안전 높이가 없다. 부품과 벨트 위로 지나갈 높이에 팔을 두고 t를 누른다")
            return
        why = self.ready()
        if why is not None:
            self.term.say(why or "팔이 움직이는 중이다")
            return
        got = self.blocks.stable()
        if isinstance(got, str):
            self.term.say(got)
            return
        name, u, v = got
        x, y = ac.pixel_to_arm(f, u, v)
        if not ac.trusted(f, x, y):
            self.term.say("블럭이 보정한 범위 밖이다(X %.1f Y %.1f). 그 근처에 점을 더 모은다" % (x, y))
            return
        z = f["hover_z"]
        z_min = mb.arm_setting(self.cfg, self.arm.name, "z_min_mm")
        if z_min is not None and z < z_min:
            self.term.say("보정 높이 Z %.1f가 하한 %.1f보다 낮다" % (z, z_min))
            return
        self.move_to = dict(self.status["pose"], x=x, y=y, z=z)
        loo = "-" if f["loo_max_mm"] is None else "%.1f" % f["loo_max_mm"]
        self.term.say("%s (%d, %d) 위로 간다: X %.1f Y %.1f Z %.1f (한 점 뺀 오차 최대 %s mm)."
                      " 팔 주변이 비었으면 y, 아니면 아무 키" % (name, u, v, x, y, z, loo))

    def go(self, target):
        if self.stopped():
            return
        why = self.ready()
        if why is not None:
            self.term.say(why or "팔이 움직이는 중이다")
            return
        # 올라가서 → 블럭 위로 옮기고 → 보정 높이로 내려간다. 저장한 자리로 가기(g)와 같은 길이다.
        safe_z = mb.arm_setting(self.cfg, self.arm.name, "safe_z_mm")
        if not self.arm.goto(target, safe_z, self.cfg["feed_mm_min"]):
            self.term.say("팔 자리를 읽지 못해 가지 않는다")
            return
        self.sent("블럭 위로 가기", "pose")

    def on_key(self, key):
        if self.move_to is not None:
            target, self.move_to = self.move_to, None
            if key == "y":
                self.go(target)
            else:
                self.term.say("블럭 위로 가기 취소")
            return True
        if key == "m":
            self.mark()
        elif key == "n":
            self.mark_arm_first()
        elif key == "e":
            self.erase()
        elif key == "k":
            self.show_fit()
        elif key == "o":
            self.ask_move()
        else:
            return super().on_key(key)
        return True

    def status_line(self):
        now = self.blocks.latest()
        if now is None:
            seen = "카메라 대기"
        elif len(now) == 1:
            seen = "블럭 %s(%d,%d)" % now[0]
        else:
            seen = "블럭 %d개" % len(now)
        text = "%s | %s | 점 %d" % (self.arm_text(), seen, len(self.points))
        f = self.fitted()
        if f is not None and f["loo_max_mm"] is not None:
            text += " | 오차 %.1fmm" % f["loo_max_mm"]
        if self.pixel is not None:
            text += " | 픽셀 잡음→팔 옮기고 m"
        if self.arm_pose is not None:
            text += " | 팔 잡음→팔 치우고 m"
        return "%s %s" % (self.arm.name, text)


def start_camera(cam, script):
    """카메라 스크립트를 올린다. 앞 스크립트를 멈추면 보드가 다시 켜지니 그동안 기다린다."""
    from camera_link import REBOOT_WAIT
    cam.stop()
    deadline = time.time() + REBOOT_WAIT
    while time.time() < deadline:
        cam.read_stdout()
        time.sleep(0.05)
    cam.exec(strip_comments(script.read_text(encoding="utf-8")))
    # IDE 화면 전송은 끈다. 블럭 자리만 읽으면 되고, 켜 두면 보드가 프레임마다 JPEG를 만든다.
    cam.streaming(False)


def ros_camera(arm, given, cfg, dev=None):
    """--ros에서 쓸 카메라 이름과 거절 이유. 픽셀은 그 팔 컨트롤러 라인의 /blocks에서 오므로 그 라인의 카메라다.
    given(--camera)을 다르게 주면 (None, 이유)다."""
    controller = cfg["arms"][arm].get("controller")
    _, line = devices.line_for_controller(controller, dev if dev is not None else devices.load())
    camera = (line or {}).get("camera")
    if not camera:
        return None, "컨트롤러 %s를 쓰는 라인이나 그 라인의 카메라가 config/devices.json에 없다" % controller
    if given and given != camera:
        return None, ("--ros에서는 %s 라인 카메라 %s의 /blocks를 받는다. --camera %s로 저장하면 다른 카메라의"
                      " 픽셀이 섞이니 하지 않는다. --camera를 빼거나 %s로 준다" % (arm, camera, given, camera))
    return camera, None


def run_ros(args, cfg, path, points, camera):
    """--ros: 포트·카메라를 열지 않고 컨트롤러 노드와 라인의 /blocks 토픽으로 보정한다."""
    from arm_ros import RosBlocks, open_ros_arms
    link, arms = open_ros_arms(cfg, only=args.arm)
    try:
        if not at.wait_for_node(arms[args.arm]):
            print("컨트롤러 노드가 없다. cell.sh로 띄웠는지 본다")
            return 1
        _, line = devices.line_for_controller(cfg["arms"][args.arm].get("controller"))
        blocks = RosBlocks(link, (line or {}).get("namespace", ""))
        with Terminal() as term:
            tele = Calib(cfg, arms, args.arm, term, blocks, path, camera, points, args.part)
            term.say("보정 %s ↔ %s, 점 %d개로 시작 (%s). 컨트롤러 노드를 거친다 (cell.sh)" % (
                args.arm, camera, len(points), path.name))
            term.say(CALIB_HELP)
            term.say(at.HELP)
            next_poll = 0.0
            try:
                while True:
                    now = time.time()
                    if now >= next_poll:
                        tele.poll()
                        next_poll = now + at.POLL_SEC
                    if tele.blow_off_at is not None and now >= tele.blow_off_at:
                        tele.arm.pump("off")
                        tele.blow_off_at = None
                    blocks.poll()
                    term.show(tele.status_line())
                    key = term.key(0.02)
                    if key and not tele.on_key(key):
                        break
            except KeyboardInterrupt:
                pass
    finally:
        link.close()
    print("점 %d개, %s" % (len(points), path))
    return 0


def main():
    ap = argparse.ArgumentParser(description="카메라 픽셀 → 팔 좌표 평면 보정")
    ap.add_argument("--arm", required=True, help="config/arms.json의 팔 이름")
    ap.add_argument("--camera", default=None,
                    help="config/devices.json의 카메라 이름. 없으면 cam1, --ros면 그 팔 컨트롤러 라인의 카메라")
    ap.add_argument("--port", default="", help="카메라 포트 경로. 주면 --camera의 포트 대신 쓴다")
    ap.add_argument("--new", action="store_true", help="모은 점을 버리고 처음부터 모은다")
    ap.add_argument("--part", default="", help="부품 이름(cyl, poly …). 집는 높이가 다른 부품마다 보정 파일을 나눈다")
    ap.add_argument("--ros", action="store_true", help="포트·카메라 대신 cell.sh로 띄운 컨트롤러 노드와 /blocks를 쓴다")
    ap.add_argument("--detect", choices=sorted(BOARD_SCRIPTS), default="block",
                    help="block: 다섯 색 블럭(camera-ros.py), obj: 벨트보다 밝은 물건(camera-obj.py)")
    args = ap.parse_args()
    board_script = BOARD_SCRIPTS[args.detect]
    if args.ros and args.detect != "block":
        print("--ros에서는 --detect를 무시한다. 카메라 스크립트는 런치의 detect:=로 고른다")
    if not sys.stdin.isatty():
        print("키 입력을 받을 터미널이 없다. 터미널에서 직접 실행한다")
        return 1
    cfg = mb.load_config()
    if args.arm not in cfg["arms"]:
        print("그런 팔이 없다: %s (%s)" % (args.arm, ", ".join(cfg["arms"])))
        return 1
    if args.part and not re.fullmatch(r"[a-z0-9_-]+", args.part):
        print("--part는 영문 소문자·숫자·-·_만 쓴다: %s" % args.part)
        return 1
    if args.ros:
        camera, why = ros_camera(args.arm, args.camera, cfg)
        if why:
            print(why)
            return 1
    else:
        camera = args.camera or "cam1"
    args.camera = camera
    path = ac.calib_path(args.arm, camera, args.part)
    old = None if args.new else ac.load(path)
    points = list(old["points"]) if old else []

    if args.ros:
        return run_ros(args, cfg, path, points, camera)

    from camera_link import find_camera_port, open_camera

    class Log:
        info = staticmethod(print)
    try:
        ctrls, arms = mb.open_arms(cfg, only=args.arm)
    except serial.SerialException as exc:
        print("팔 포트를 열지 못했다: %s" % exc)
        return 1
    try:
        cam, _ = open_camera(find_camera_port(args.port or args.camera), "auto", Log)
    except Exception as exc:
        hint = " (OpenMV IDE나 라인이 카메라를 쓰고 있으면 끈다)" if any(w in str(exc).lower() for w in ("busy", "lock")) else ""
        print("카메라를 열지 못했다: %s%s" % (exc, hint))
        for ctrl in ctrls.values():
            ctrl.ser.close()
        return 1
    with Terminal() as term:
        blocks = Blocks(cam, term.say)
        tele = Calib(cfg, arms, args.arm, term, blocks, path, args.camera, points, args.part)
        try:
            term.say("카메라에 %s를 올린다. 노출을 잡을 때까지 몇 초 걸린다" % board_script.name)
            start_camera(cam, board_script)
            term.say("보정 %s ↔ %s, 점 %d개로 시작 (%s)" % (args.arm, args.camera, len(points), path.name))
            term.say(CALIB_HELP)
            term.say(at.HELP)
            next_poll = 0.0
            while True:
                now = time.time()
                if now >= next_poll:
                    tele.poll()
                    next_poll = now + at.POLL_SEC
                if tele.blow_off_at is not None and now >= tele.blow_off_at:
                    tele.arm.pump("off")
                    tele.blow_off_at = None
                blocks.poll()
                term.show(tele.status_line())
                key = term.key(0.02)
                if key and not tele.on_key(key):
                    break
        except KeyboardInterrupt:
            pass
        except serial.SerialException as exc:
            term.say("포트 오류로 끝낸다: %s" % exc)
        finally:
            for ctrl in ctrls.values():
                ctrl.ser.close()
            try:
                cam.stop()
                cam.streaming(False)
            except Exception as exc:
                print("카메라 정리 중 오류: %s" % exc, file=sys.stderr)
            finally:
                cam.disconnect()
    print("점 %d개, %s" % (len(points), path))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
