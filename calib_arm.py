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
#   v        벨트로 훑기. 팔은 두고 벨트로 부품을 옮기며 점을 모은다(아래)
#
# 벨트 중앙 집기 (--center MM)
#   무거운 원기둥은 가운데를 잡아야 기울지 않는다. 원기둥은 벨트를 가로질러 놓이니 가운데가 곧 벨트 중앙이다.
#   벨트로 훑기에서 벨트 방향을 잰 놓임(원기둥을 벨트 가운데에 둔 자리)을 지나는 벨트 방향 선이 벨트 중앙선이다.
#   --center를 주면 집을 때(o, arm_cmd.py) 벨트 방향 위치는 카메라로 정하고, 옆 위치는 중앙선 위로 옮겨 잡는다.
#   물건 가운데가 중앙선에서 MM보다 벗어나 있으면 집지 않는다. 값은 보정 파일(center_tol_mm)에 남는다.
#
# 벨트로 훑기 (v)
#   부품은 벨트 위에서만 집으니, 벨트가 부품을 옮기게 하고 팔 좌표는 벨트가 간 거리로 계산한다.
#   부품 팔 좌표 = 기준 점의 팔 좌표 + (지금 D − 기준 점의 D) × 벨트 방향(벨트 1 mm에 팔 X·Y가 움직이는 양)
#   1. 부품을 롤러 가까이(롤러에 닿지 않게) 벨트 한쪽 가장자리에 둔다. n으로 컵을 부품 가운데에 대고
#      팔 좌표를 잡고, 팔을 화면 밖으로 치운 뒤 m. 이 점이 기준 점이다
#   2. v → 부품이 롤러에서 멀어지는 쪽 벨트 키(, 또는 .) → y. 벨트가 --belt-dir mm 옮긴다
#   3. 부품을 건드리지 말고 컵을 다시 부품 가운데에 대고 m. 두 점으로 벨트 방향을 잰다
#   4. 팔을 화면 밖으로 치우고 v → 같은 벨트 키 → y. 팔은 그대로 두고 벨트를 --belt-step mm씩 옮기며
#      점을 모은다. 부품이 측정 범위 끝에 가까워지거나, 직선에서 벗어나거나, --belt-max mm를 가면 멈춘다
#   5. 부품을 벨트 반대쪽 가장자리로 옮겨 1처럼 기준 점을 잡고, v로 그 줄을 훑는다(벨트 방향은 이미 안다)
#      원기둥은 축을 벨트와 수직으로 두니 옆으로 몇 mm밖에 못 옮긴다. 그 옆 간격이 좌우(거울상)를 가르는 근거다
#   벨트만 움직이고 팔은 움직이지 않는다. 아무 키나 누르면 지금 칸을 마치고 멈춘다.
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
                 "obj": Path(__file__).with_name("camera-obj.py"),
                 "color": Path(__file__).with_name("camera-color.py")}
BLOCK_RE = re.compile(r"([A-Z]+)@(-?\d+),(-?\d+)")
# 픽셀을 잡을 때 이 시간(초) 안의 읽기를 모은다. 그 안에서 블럭이 이만큼(px) 넘게 흔들리면 다시 잡는다.
STABLE_SEC = 1.0
STABLE_PX = 3.0
MIN_READS = 3
CALIB_HELP = "m 점 잡기  n 팔 좌표 먼저  e 취소/지우기  k 결과  o→y 블럭 위로 가 보기  v 벨트로 훑기"
# 벨트로 훑기의 기본값(mm). 명령 줄에서 바꾼다.
BELT_STEP_MM = 8.0       # 한 칸
BELT_DIR_MM = 30.0       # 벨트 방향을 잴 때 옮기는 거리
BELT_MAX_MM = 80.0       # 한 줄에서 옮기는 최대 거리
BELT_SETTLE_SEC = 0.3    # 벨트가 선 뒤 부품이 가라앉기를 기다리는 시간. 그 뒤 STABLE_SEC 동안 읽은 자리를 쓴다
BELT_WAIT_SEC = 8.0      # 한 칸이 끝나기까지, 또는 끝난 뒤 부품을 다시 잡기까지 기다리는 최대 시간
BELT_D_TOL = 0.1         # 벨트 위치(D)가 같다고 보는 차이
BELT_LINE_PX = 3.0       # 벨트 점이 지금까지의 직선에서 이만큼 벗어나면 넣지 않고 멈춘다
BELT_EDGE_PX = 25.0      # 다음 칸 예상 가운데가 측정 범위 끝에서 이만큼 안쪽이 아니면 멈춘다. 원기둥은
                         # 벨트 방향으로 약 45 px라 가운데가 끝에서 25 px 안쪽이어야 몸통이 범위에 다 든다
# 벨트 방향을 잴 때 컵으로 잰 거리(벨트 D 1당 팔 mm)가 이 범위 밖이면 컵을 비켜 댔다고 보고 다시 재게 한다.
# 계산은 D 1 = 1 mm로 하지만, 컵을 비켜 댄 만큼 방향과 기준 점도 틀어진다. 20 mm를 재면 8%는 1.6 mm다.
BELT_SCALE_OK = (0.92, 1.08)
ROI_RE = re.compile(r"^(?:SEARCH_ROI|OBJ_ROI) = \((\d+), (\d+), (\d+), (\d+)\)", re.M)


def board_roi(script):
    """카메라 스크립트의 측정 범위 (x, y, w, h). 찾지 못하면 None."""
    m = ROI_RE.search(script.read_text(encoding="utf-8"))
    return tuple(int(v) for v in m.groups()) if m else None


# 벨트 1 mm당 팔 (X, Y) 이동. 계산은 arm_calib에 있다(벨트 중앙선도 같은 점으로 정한다).
belt_vector = ac.belt_vector


belt_xy = ac.belt_xy


def inside(roi, uv, margin):
    """(u, v)가 측정 범위 roi (x, y, w, h)의 가장자리에서 margin px 넘게 안쪽인지."""
    x, y, w, h = roi
    return x + margin <= uv[0] <= x + w - margin and y + margin <= uv[1] <= y + h - margin


def line_predict(seen, d):
    """(D, u, v) 기록을 직선으로 맞춰 D에서의 (u, v)를 낸다. 점이 둘보다 적으면 None."""
    if len(seen) < 2:
        return None
    ds = [s[0] for s in seen]
    mean_d = sum(ds) / len(ds)
    var = sum((x - mean_d) ** 2 for x in ds)
    if var <= 0:
        return None
    out = []
    for k in (1, 2):
        vals = [s[k] for s in seen]
        mean_v = sum(vals) / len(vals)
        slope = sum((x - mean_d) * (y - mean_v) for x, y in zip(ds, vals)) / var
        out.append(mean_v + slope * (d - mean_d))
    return tuple(out)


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
        self.pixel_d = None      # 그 픽셀을 잡을 때의 벨트 위치(D)
        self.arm_pose = None     # n으로 먼저 잡은 팔 좌표. 다음 m에서 픽셀과 짝짓는다
        self.arm_d = None        # 그 팔 좌표를 잡을 때의 벨트 위치(D)
        self.move_to = None      # o 뒤에 y를 기다리는 목표 자리
        self.belt_run = None         # 벨트로 훑기(v) 진행 상태
        self.belt_opts = {"step": BELT_STEP_MM, "dir": BELT_DIR_MM, "max": BELT_MAX_MM}
        self.roi = None          # 카메라 측정 범위 (x, y, w, h). 모르면 None
        self.center_tol = None   # 벨트 중앙 집기 허용 mm(--center). None이면 중앙 집기가 아니다

    def save(self):
        ac.save(self.path, self.arm.name, self.camera, self.points, self.part, self.center_tol)

    def fitted(self):
        return ac.summarize(self.points)

    def current_d(self):
        return None if self.status is None else self.status.get("d")

    def add_point(self, name, u, v, p, extra=None):
        point = {"u": u, "v": v, "block": name, "x": p["x"], "y": p["y"], "z": p["z"],
                 "time": datetime.now().astimezone().isoformat(timespec="seconds")}
        point.update(extra or {})
        self.points.append(point)
        self.save()
        how = {"belt": " (벨트로 계산)", "belt-dir": " (벨트 방향 재기)"}.get(point.get("source"), "")
        self.term.say("점 %d%s: 픽셀 (%d, %d) → 팔 X %.2f Y %.2f Z %.2f  저장 %s" % (
            len(self.points), how, u, v, p["x"], p["y"], p["z"], self.path.name))
        self.show_fit(short=True)

    def belt_moved(self, d0):
        """d0을 잡은 뒤 벨트가 움직였으면 True. 둘 중 하나라도 모르면 따지지 않는다."""
        d = self.current_d()
        return d0 is not None and d is not None and abs(d - d0) > BELT_D_TOL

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
        self.arm_d = self.current_d()
        p = self.arm_pose
        self.term.say("팔 좌표 잡음: X %.2f Y %.2f Z %.2f. 블럭을 건드리지 말고 팔을 올려 카메라 화면 밖으로"
                      " 치운 뒤 m. 취소는 e" % (p["x"], p["y"], p["z"]))

    def mark(self):
        if self.arm_pose is not None:
            if self.belt_moved(self.arm_d):
                self.term.say("팔 좌표를 잡은 뒤 벨트가 움직였다. e로 취소하고 다시 잡는다")
                return
            got = self.blocks.stable()
            if isinstance(got, str):
                self.term.say(got)
                return
            name, u, v = got
            p, self.arm_pose = self.arm_pose, None
            self.add_point(name, u, v, p, {"d": self.arm_d, "source": "manual"})
            return
        if self.pixel is None:
            got = self.blocks.stable()
            if isinstance(got, str):
                if self.blocks.latest() == []:
                    got += ". 팔 끝이 블럭을 가리고 있으면 n으로 팔 좌표부터 잡는다"
                self.term.say(got)
                return
            self.pixel = got
            self.pixel_d = self.current_d()
            self.term.say("픽셀 잡음: %s (%d, %d). 팔 끝을 블럭 가운데 바로 위로 옮긴 뒤 m. 취소는 e" % got)
            return
        why = self.ready()
        if why is not None:
            self.term.say(why or "팔이 움직이는 중이다. 멈춘 뒤 m")
            return
        if self.belt_moved(self.pixel_d):
            self.term.say("픽셀을 잡은 뒤 벨트가 움직였다. e로 취소하고 다시 잡는다")
            return
        name, u, v = self.pixel
        self.pixel = None
        extra = {"d": self.pixel_d, "source": "manual"}
        teach = self.belt_run is not None and self.belt_run["phase"] == "teach"
        if teach:
            ref = self.belt_run["ref"]
            extra.update(source="belt-dir", belt_from={k: ref[k] for k in ("x", "y", "z", "d")})
        self.add_point(name, u, v, self.status["pose"], extra)
        if teach:
            self.finish_belt_dir()

    def erase(self):
        if self.belt_run is not None and self.belt_run["phase"] == "teach":
            self.end_belt("벨트 방향 재기 취소")
        elif self.pixel is not None:
            self.pixel = None
            self.term.say("잡던 픽셀 취소")
        elif self.arm_pose is not None:
            self.arm_pose = None
            self.term.say("먼저 잡은 팔 좌표 취소")
        elif self.points:
            gone = self.points.pop()
            self.save()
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
            tag = {"belt": "  벨트", "belt-dir": "  방향"}.get(p.get("source"), "")
            self.term.say("  %d  픽셀 (%3d, %3d)  팔 (%7.2f, %7.2f)  오차 %.1f  한 점 뺀 %s%s" % (
                i, p["u"], p["v"], p["x"], p["y"], e, le, tag))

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
        try:
            x, y, side = ac.pick_xy({"fit": f, "center_tol_mm": self.center_tol}, u, v)
        except ValueError as exc:
            self.term.say(str(exc))
            return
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
        center = "" if side is None else " 벨트 중앙선 위로(물건 가운데 %+.1f mm)." % side
        self.term.say("%s (%d, %d) 위로 간다: X %.1f Y %.1f Z %.1f (한 점 뺀 오차 최대 %s mm).%s"
                      " 팔 주변이 비었으면 y, 아니면 아무 키" % (name, u, v, x, y, z, loo, center))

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

    # ---- 벨트로 훑기 (v) ----

    def belt_anchor(self):
        """(기준 점, None)이나 (None, 못 쓰는 이유). 마지막 점이 사람이 잡은 점이고, 그 뒤 벨트와 부품이 그대로여야 한다."""
        if not self.points:
            return None, "기준 점이 없다. 부품 가운데에 n으로 팔 좌표를 잡고, 팔을 치운 뒤 m"
        ref = self.points[-1]
        if ref.get("source") not in ("manual", "belt-dir") or ref.get("d") is None:
            return None, "마지막 점이 벨트 위치를 적은 수동 점이 아니다. 부품 가운데에 점을 다시 잡는다"
        d = self.current_d()
        if d is None or abs(d - ref["d"]) > BELT_D_TOL:
            return None, "마지막 점을 잡은 뒤 벨트가 움직였다. 부품 가운데에 점을 다시 잡는다"
        got = self.blocks.stable()
        if isinstance(got, str):
            return None, got
        if abs(got[1] - ref["u"]) > STABLE_PX or abs(got[2] - ref["v"]) > STABLE_PX:
            return None, ("카메라가 본 부품 (%d, %d)이 마지막 점 자리 (%d, %d)와 다르다. 팔을 화면 밖으로 치웠는지,"
                          " 부품이 밀리지 않았는지 본다" % (got[1], got[2], ref["u"], ref["v"]))
        return ref, None

    def belt_key(self):
        if self.belt_run is not None:
            self.end_belt("벨트로 훑기 멈춤")
            return
        if self.stopped():
            return
        if self.pixel is not None or self.arm_pose is not None:
            self.term.say("잡던 점이 있다. m으로 마치거나 e로 취소한 뒤 v")
            return
        why = self.ready()
        if why is not None:
            self.term.say(why or "팔이 움직이는 중이다. 멈춘 뒤 v")
            return
        ref, why = self.belt_anchor()
        if ref is None:
            self.term.say(why)
            return
        vec = belt_vector(self.points)
        self.belt_run = {"phase": "choose", "ref": ref, "vec": vec, "mode": "sweep" if vec else "dir"}
        self.term.say("벨트로 훑기: 부품이 롤러에서 멀어지는 쪽 벨트 키를 누른다. ,(D−) 또는 .(D+). 다른 키는 취소")

    def belt_choose(self, key):
        run = self.belt_run
        if key not in (",", "."):
            self.end_belt("벨트로 훑기 취소")
            return
        run["sign"] = -1.0 if key == "," else 1.0
        run["phase"] = "confirm"
        o = self.belt_opts
        if run["mode"] == "dir":
            self.term.say("벨트 방향 재기: 벨트를 %+g mm 옮긴 뒤 멈춘다. 그다음 컵을 부품 가운데에 대고 m."
                          " 팔은 움직이지 않는다. 부품이 롤러에 닿지 않을 쪽인지 보고 y, 아니면 아무 키"
                          % (run["sign"] * o["dir"]))
        else:
            vx, vy = run["vec"]
            self.term.say("이 줄 훑기: 벨트를 %+g mm씩 최대 %g mm 옮기며 점을 모은다(벨트 1 mm에 팔 X %+.3f Y %+.3f)."
                          " 팔은 움직이지 않는다. 아무 키나 누르면 멈춘다. y로 시작, 아니면 아무 키"
                          % (run["sign"] * o["step"], o["max"], vx, vy))

    def belt_begin(self):
        run = self.belt_run
        why = self.ready()
        if why is not None:
            self.end_belt("벨트로 훑기 취소: %s" % (why or "팔이 움직이는 중이다"))
            return
        ref = run["ref"]
        run.update(seen=[(ref["d"], ref["u"], ref["v"])], traveled=0.0, added=0)
        mm = self.belt_opts["dir"] if run["mode"] == "dir" else self.belt_opts["step"]
        self.belt_move(run["sign"] * mm)

    def belt_move(self, mm):
        run = self.belt_run
        if self.stopped():
            self.end_belt("벨트로 훑기 멈춤")
            return
        run["expect_d"] = self.current_d() + mm
        run["last_mm"] = mm
        try:
            self.arm.belt(mm)
        except Exception as exc:
            self.end_belt("벨트 명령을 보내지 못했다: %s" % exc)
            return
        self.sent("벨트 %+g mm" % mm, "d")
        run["phase"] = "move"
        run["deadline"] = time.time() + BELT_WAIT_SEC

    def tick(self, now):
        """벨트로 훑는 중이면 벨트가 섰는지, 부품을 다시 잡았는지 본다. 메인 루프가 자주 부른다."""
        run = self.belt_run
        if run is None:
            return
        if run["phase"] == "move":
            why = self.ready()
            if why:
                self.end_belt("벨트로 훑기 멈춤: %s" % why)
            elif why is None:
                d = self.current_d()
                if d is None or abs(d - run["expect_d"]) > BELT_D_TOL:
                    self.end_belt("벨트가 %+g mm 가야 하는데 D가 %s다(예상 %.2f). 멈춘다" % (
                        run["last_mm"], "모름" if d is None else "%.2f" % d, run["expect_d"]))
                    return
                run["phase"] = "settle"
                run["look_at"] = now + BELT_SETTLE_SEC + STABLE_SEC
                run["deadline"] = run["look_at"] + BELT_WAIT_SEC
            elif now > run["deadline"]:
                self.end_belt("벨트가 %.0f초 안에 서지 않았다. 멈춘다" % BELT_WAIT_SEC)
        elif run["phase"] == "settle" and now >= run["look_at"]:
            got = self.blocks.stable()
            if not isinstance(got, str):
                self.belt_seen(got)
            elif now > run["deadline"]:
                self.end_belt("벨트를 옮긴 뒤 부품을 다시 잡지 못했다: %s" % got)

    def belt_seen(self, got):
        run = self.belt_run
        name, u, v = got
        d = self.current_d()
        if run["mode"] == "dir":
            run["phase"] = "teach"
            self.pixel, self.pixel_d = got, d
            self.term.say("벨트 방향을 잴 차례: 부품 (%d, %d)을 건드리지 말고 컵을 부품 가운데에 대고 m."
                          " 그만두려면 e" % (u, v))
            return
        pred = line_predict(run["seen"], d)
        if pred is not None and max(abs(pred[0] - u), abs(pred[1] - v)) > BELT_LINE_PX:
            self.end_belt("부품 자리 (%d, %d)가 지금까지의 직선 (%.0f, %.0f)에서 벗어났다. 측정 범위 끝에 걸렸거나"
                          " 부품이 미끄러졌다. 이 점은 넣지 않고 멈춘다. %d점을 모았다" % (
                              u, v, pred[0], pred[1], run["added"]))
            return
        ref = run["ref"]
        x, y = belt_xy(ref, run["vec"], d)
        self.add_point(name, u, v, {"x": x, "y": y, "z": ref["z"]}, {
            "d": d, "source": "belt", "belt_from": {k: ref[k] for k in ("x", "y", "z", "d")}})
        run["seen"].append((d, u, v))
        run["added"] += 1
        run["traveled"] += abs(run["last_mm"])
        step = run["sign"] * self.belt_opts["step"]
        if run["traveled"] + abs(step) > self.belt_opts["max"] + 1e-6:
            self.end_belt("줄 끝: 벨트 %g mm를 가며 %d점을 모았다" % (run["traveled"], run["added"]))
            return
        nxt = line_predict(run["seen"], d + step)
        if nxt is not None and self.roi is not None and not inside(self.roi, nxt, BELT_EDGE_PX):
            self.end_belt("다음 칸 예상 자리 (%.0f, %.0f)가 측정 범위 끝에 가까워 멈춘다. %d점을 모았다" % (
                nxt[0], nxt[1], run["added"]))
            return
        self.belt_move(step)

    def finish_belt_dir(self):
        vec = belt_vector(self.points)
        self.belt_run = None
        if vec is None:
            self.term.say("벨트 방향을 재지 못했다. 두 점의 벨트 위치 차이가 너무 작다")
            return
        raw = ac.measured_belt_vector(self.points)
        scale = (raw[0] ** 2 + raw[1] ** 2) ** 0.5
        self.term.say("벨트 방향: 벨트 D 1에 팔 X %+.3f Y %+.3f. 컵으로 잰 거리는 %.3f mm이고, 벨트로 계산하는 점은"
                      " D 1 = %g mm로 계산한다" % (vec[0], vec[1], scale, ac.BELT_MM_PER_D))
        if not BELT_SCALE_OK[0] <= scale <= BELT_SCALE_OK[1]:
            self.term.say("컵으로 잰 거리가 %.2f mm로 %g에서 많이 벗어났다. 두 번 가운데 한 번 컵을 비켜 댔을 수 있다"
                          "(방향도 그만큼 틀어진다). e로 이 점을 지우고 다시 잰다" % (scale, ac.BELT_MM_PER_D))
        self.term.say("팔을 화면 밖으로 치운 뒤 v → 같은 벨트 키 → y로 이 줄을 훑는다")

    def end_belt(self, msg):
        if self.belt_run is not None and self.belt_run["phase"] == "teach":
            self.pixel = None   # 벨트 방향 재기로 자동으로 잡은 픽셀이다. 남겨 두면 다음 m과 짝지어진다
        self.belt_run = None
        self.term.say(msg)

    def on_key(self, key):
        if self.move_to is not None:
            target, self.move_to = self.move_to, None
            if key == "y":
                self.go(target)
            else:
                self.term.say("블럭 위로 가기 취소")
            return True
        if self.belt_run is not None:
            phase = self.belt_run["phase"]
            if phase == "choose":
                self.belt_choose(key)
                return True
            if phase == "confirm":
                if key == "y":
                    self.belt_begin()
                else:
                    self.end_belt("벨트로 훑기 취소")
                return True
            if phase in ("move", "settle"):
                self.end_belt("벨트로 훑기 멈춤 (키를 눌렀다). 보낸 칸은 끝까지 간다")
                return True
            # teach: 팔을 옮겨 컵을 대야 하니 조종 키·m·e·v를 그대로 받는다
        if key == "v":
            self.belt_key()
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
        if self.belt_run is not None:
            text += " | 벨트 훑기: %s" % {"choose": "벨트 키 고르기", "confirm": "y 기다림",
                                         "move": "벨트 옮기는 중", "settle": "부품 보는 중",
                                         "teach": "컵 대고 m"}[self.belt_run["phase"]]
            if self.belt_run["phase"] in ("move", "settle") and self.belt_run["mode"] == "sweep":
                text += " %d점" % self.belt_run["added"]
        return "%s %s" % (self.arm.name, text)


def start_camera(cam, script, camera=None):
    """카메라 스크립트를 올린다. 앞 스크립트를 멈추면 보드가 다시 켜지니 그동안 기다린다.
    camera(cam1 …)를 주면 그 카메라의 상수를 config/camera.json에서 바꿔 넣는다(camera_params.py)."""
    import camera_params
    from camera_link import REBOOT_WAIT
    cam.stop()
    deadline = time.time() + REBOOT_WAIT
    while time.time() < deadline:
        cam.read_stdout()
        time.sleep(0.05)
    text, notes = camera_params.prepare(script, camera)
    for note in notes:
        print(note)
    cam.exec(text)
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
            tele.belt_opts = belt_opts(args)
            tele.center_tol = args.center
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
                    tele.tick(now)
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


def belt_opts(args):
    return {"step": args.belt_step, "dir": args.belt_dir, "max": args.belt_max}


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
                    help="block: 다섯 색 블럭(camera-ros.py), obj: 벨트보다 밝은 물건(camera-obj.py), "
                         "color: 색으로 찾는 부품(camera-color.py)")
    ap.add_argument("--belt-step", type=float, default=BELT_STEP_MM, help="벨트로 훑기(v) 한 칸 mm")
    ap.add_argument("--belt-dir", type=float, default=BELT_DIR_MM, help="벨트 방향을 잴 때 옮기는 mm")
    ap.add_argument("--belt-max", type=float, default=BELT_MAX_MM, help="벨트로 훑기 한 줄 최대 mm")
    ap.add_argument("--center", type=float, default=None,
                    help="벨트 중앙 집기 허용 mm. 무거운 원기둥처럼 가운데를 잡아야 하는 부품에 준다. "
                         "집을 때 벨트 중앙선 위로 옮겨 잡고, 이보다 벗어나면 집지 않는다. 보정 파일에 남고, 0이면 끈다")
    args = ap.parse_args()
    for name in ("belt_step", "belt_dir", "belt_max"):
        if not 0 < getattr(args, name) <= 200:
            print("--%s는 0보다 크고 200 이하 mm다: %g" % (name.replace("_", "-"), getattr(args, name)))
            return 1
    if args.belt_dir < 5:
        print("--belt-dir가 너무 짧다. 벨트 방향을 재려면 5 mm 이상 옮긴다")
        return 1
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
    if args.center is None and old:
        args.center = old.get("center_tol_mm")   # 주지 않으면 보정 파일에 있던 값을 이어 쓴다
    if args.center is not None and not 0 <= args.center <= 30:
        print("--center는 0~30 mm다: %g" % args.center)
        return 1
    if args.center == 0:
        args.center = None
    refreshed = ac.refresh_belt_points(points) if old else 0
    if old and (old.get("center_tol_mm") != args.center or refreshed or ac.summarize(points) != old.get("fit")):
        # 점을 더 모으지 않고 끝내도 바뀐 설정·계산이 집는 쪽(arm_cmd.py)에 닿게 바로 쓴다
        ac.save(path, args.arm, camera, points, args.part, args.center)
        if refreshed:
            print("벨트로 계산한 점 %d개를 벨트 D 1 = %g mm로 다시 계산했다" % (refreshed, ac.BELT_MM_PER_D))
        print("보정 파일을 지금 계산으로 다시 썼다 (%s, 벨트 중앙 집기 %s)" % (
            path.name, "끔" if args.center is None else "허용 %g mm" % args.center))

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
        tele.belt_opts = belt_opts(args)
        tele.center_tol = args.center
        tele.roi = board_roi(board_script)
        try:
            term.say("카메라에 %s를 올린다. 노출을 잡을 때까지 몇 초 걸린다" % board_script.name)
            start_camera(cam, board_script, args.camera)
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
                tele.tick(now)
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
