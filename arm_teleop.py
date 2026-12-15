#!/usr/bin/env python3
# 터미널에서 키로 Mirobot을 움직이고, 집는 자리·놓는 자리를 이름 붙여 저장한다.
# tmux에서는 arm.sh로 띄운다. 라인(giro_line.sh)과 같은 포트를 쓰니 동시에 돌리지 않는다.
# 셀 런치(cell.sh)가 포트를 쥐고 있으면 --ros로 띄운다. 포트를 열지 않고 /armN/state·cmd 토픽으로 움직인다.
#
#   python3 arm_teleop.py
#   python3 arm_teleop.py --arm arm2
#   python3 arm_teleop.py --arm arm2 --only      # 이 팔과 그 컨트롤러만 연다. arm.sh가 팔마다 한 칸씩 띄울 때 쓴다
#   python3 arm_teleop.py --arm arm2 --ros       # 포트 대신 cell.sh로 띄운 컨트롤러 노드를 거친다(ROS 2 환경을 불러온 셸에서)
#
# 키
#   1 2        조종할 팔 고르기 (config/arms.json에 적힌 순서)
#   w s        X +/-                 a d   Y +/-
#   r f        Z +/- (위·아래)        z c   끝단 회전 C +/-
#   + -        한 칸 크기 바꾸기 1 → 5 → 10 → 20 (mm, °)
#   j          관절 모드 켜고 끄기. 관절 모드에서는 1~6으로 관절을 고르고 w s로 그 관절을 +/- 돌린다
#              관절로 움직일 때는 Z 하한(z_min_mm)을 미리 따지지 못한다. 작은 칸으로 보면서 움직인다
#   p          흡착 켜고 끄기         b     불어서 놓기 (0.5초 불고 끈다)
#   , .        벨트 -/+ 10 mm. - 가 카메라 쪽이다. 고른 팔 컨트롤러의 D축으로 간다
#   스페이스   지금 자리를 이름 붙여 저장       g  저장한 자리로 가기     l  저장한 자리 목록
#   t          지금 Z를 안전 높이로 정하기. 저장한 자리로 갈 때 이 높이로 올라 지나간다
#   h → y      원점 복귀. 팔 전체가 움직여 y로 한 번 더 확인받는다
#   u → y      컨트롤러 USB 쪽 일시 정지(Hold)를 푼다. 쌓여 있던 명령이 바로 실행되니 y로 한 번 더 확인받는다
#              컨트롤러는 켜지거나 USB가 새로 붙으면 Hold로 시작한다. 그때 한 번 푼다
#   q          끝. 흡착은 켜 둔 그대로 둔다. 부품을 들고 있으면 먼저 내려놓는다
#
# 움직이는 키는 팔이 Idle일 때만 받는다. 키를 누르고 있어도 이동이 쌓이지 않는다.
# 저장한 자리로 갈 때는 안전 높이로 올라 → 목표 위로 옮기고 → 내려간다. 안전 높이가 없으면 가지 않는다.
# --ros에서는 자리 이름을 노드에 보낸다. 그 자리가 다른 컨트롤러의 벨트 위(belt 표시)면 노드가 내려가지 않고
# 안전 높이에서 멈춘다(그 벨트가 돌 수 있다). 벨트가 돌아도 팔이 서 있으면 노드가 Idle로 알려 키가 먹는다.
# 자리는 config/arm_poses.json에 팔마다 저장한다. 직교 좌표와 관절 각도를 같이 남긴다.
# 비상 정지는 컨트롤러의 정지 버튼으로 한다. 이 도구는 정지 명령을 따로 보내지 않는다.
# 컨트롤러가 명령에 SDing으로 답하면 명령을 쌓아 둔 것이라, 그 뒤로는 아무 명령도 보내지 않는다.

import argparse
import copy
import json
import re
import shutil
import sys
import time
from datetime import datetime
from pathlib import Path

import serial

import devices
import mirobot as mb
from term_keys import Terminal, width

POSES = mb.ROOT / "config" / "arm_poses.json"
STEPS = (1.0, 5.0, 10.0, 20.0)
BELT_STEP = 10.0
POLL_SEC = 0.2
# 이동을 보낸 직후에는 상태가 아직 Idle로 올 수 있다. 이 시간 동안은 Idle이어도 움직이는 중으로 본다.
GRACE_SEC = 0.4
BLOW_SEC = 0.5
# --ros에서 컨트롤러 노드의 상태가 이 시간(초) 안에 안 오면 노드가 없는 것으로 본다.
NODE_WAIT_SEC = 2.0
# 이동·흡착을 보내고 이만큼 지나도 상태가 그대로면 받지 않은 것으로 알린다.
CHECK_SEC = 1.5
# 컨트롤러가 명령에 이 말로 답하면 바로 실행하지 않고 쌓아 둔 것이다. 2026-11-26 실물에서 흡착 켜기가
# 나중에 실행되고 끄기는 먹지 않아 전원을 꺼야 했다. 이 답을 받으면 그 뒤로는 아무 명령도 보내지 않는다.
HALT_REPLIES = ("SDing",)
JOG = {"w": (1, 0, 0, 0), "s": (-1, 0, 0, 0), "a": (0, 1, 0, 0), "d": (0, -1, 0, 0),
       "r": (0, 0, 1, 0), "f": (0, 0, -1, 0), "z": (0, 0, 0, 1), "c": (0, 0, 0, -1)}
# 키 설명은 여기 한 곳에만 둔다. (키, 짧은 이름, 설명). 짧은 이름은 조종 칸의 한 줄 도움말,
# 설명은 arm.sh 설명 칸(--keys)이 쓴다.
KEY_HELP = (
    ("1 2", "팔", "조종할 팔 고르기"),
    ("w s", "X", "X +/-"),
    ("a d", "Y", "Y +/-"),
    ("r f", "Z", "Z +/- (위·아래)"),
    ("z c", "회전", "끝단 회전 C +/-"),
    ("+ -", "칸", "한 칸 크기 1·5·10·20"),
    ("j", "관절", "관절 모드 켜기/끄기"),
    ("1~6 w s", "관절조작", "관절 모드: 관절 고르고 +/-"),
    ("p", "흡착", "흡착 켜기/끄기"),
    ("b", "놓기", "0.5초 불어서 놓기"),
    (", .", "벨트", "벨트 -/+10mm (- 카메라쪽)"),
    ("스페이스", "저장", "지금 자리를 이름 붙여 저장"),
    ("g", "가기", "저장한 자리로 가기"),
    ("l", "목록", "저장한 자리 목록"),
    ("t", "안전높이", "지금 Z를 안전 높이로"),
    ("h → y", "원점", "원점 복귀 (y로 확인)"),
    ("u → y", "풀기", "일시 정지 풀기 (y로 확인)"),
    ("?", "도움말", "키 목록을 조종 칸에"),
    ("q", "끝", "끝내기"),
)
HELP = "  ".join("%s %s" % (k, short) for k, short, _ in KEY_HELP)


def load_poses():
    if not POSES.exists():
        return {}
    with open(POSES, encoding="utf-8") as f:
        return json.load(f)


def jog_z_refusal(cfg, arm, z_now, dz):
    """조그로 Z를 dz만큼 옮길 때 막는 이유, 괜찮으면 None. 아래는 Z 하한(z_min_mm), 위는 위 조명 아래 상한
    (travel_max_mm, 집기·g가 넘지 않는 높이)이다. 가르치며 r로 올리다 조명에 닿지 않게 한다(2026-12-15 arm1도 조명 높이)."""
    z_min = mb.arm_setting(cfg, arm, "z_min_mm")
    if z_min is not None and dz < 0 and z_now + dz < z_min:
        return "Z가 하한 %.1f mm 아래로 간다. config/arms.json의 z_min_mm" % z_min
    z_max = mb.arm_setting(cfg, arm, "travel_max_mm")
    if z_max is not None and dz > 0 and z_now + dz > z_max:
        return "Z가 위 조명 아래 상한 %.1f mm 위로 간다. config/arms.json의 travel_max_mm" % z_max
    return None


def resave_entry(old, new):
    """자리를 (다시) 저장할 때 들어갈 칸과 알릴 말. 벨트 표시(belt, arm_cmd.py tag)는 자리가 그 벨트 위인 것이라
    조금 고쳐 저장해도 남긴다(2026-12-15 poly_drop을 다시 저장하자 line2 표시가 지워져 순서 기록이 끊겼다).
    카메라 기준(camera_ref)은 예전 자세와 짝이라 지우고 다시 적으라고 알린다."""
    entry = dict(new)
    notes = []
    old = old or {}
    if old.get("belt"):
        entry["belt"] = old["belt"]
        notes.append("벨트 표시 %s는 그대로 남겼다" % old["belt"])
    if old.get("camera_ref"):
        notes.append("카메라 기준(ref)은 예전 자세 것이라 지웠다. 부품을 세운 채 arm_cmd.py <팔> ref <자리>로 다시 적는다")
    return entry, notes


def save_poses(poses):
    POSES.parent.mkdir(parents=True, exist_ok=True)
    with open(POSES, "w", encoding="utf-8") as f:
        json.dump(poses, f, ensure_ascii=False, indent=2)
        f.write("\n")


class Teleop:
    def __init__(self, cfg, arms, start, term, only=False):
        self.cfg = cfg
        self.arms = arms
        self.order = list(arms)
        self.arm = arms[start]
        self.term = term
        self.step = 5.0
        self.status = None
        self.busy_until = 0.0
        self.blow_off_at = None
        self.asking = None    # y로 확인을 기다리는 일: "home" 원점 복귀, "resume" 일시 정지 풀기
        self.check = None     # 보낸 명령이 상태에 반영됐는지 볼 것
        self.halted = False   # 컨트롤러가 명령을 쌓아 두는 답을 했다. 다시 띄울 때까지 보내지 않는다
        self.only = only      # 팔 하나만 연 칸이다. 다른 팔은 그 팔의 칸에서 다룬다
        self.joint_mode = False   # j로 켠다. 켜져 있으면 1~6은 관절 고르기, w s는 그 관절 돌리기
        self.joint = 1

    def poll(self):
        # 옆 칸이 t로 정한 안전 높이 같은 값을 반영하려고 설정을 다시 읽는다. 작은 파일이라 부담이 없다.
        fresh = mb.load_config()
        for key in ("safe_z_mm", "z_min_mm", "feed_mm_min", "joint_feed_deg_min", "arms"):
            self.cfg[key] = fresh.get(key, self.cfg.get(key))
        self.status = self.arm.status()
        for line in self.arm.ctrl.pop_messages():
            self.term.say("컨트롤러: %s" % line)
            if line in HALT_REPLIES and not self.halted:
                self.halted = True
                self.term.say("컨트롤러가 %s로 답했다. 명령을 바로 실행하지 않고 쌓아 뒀다가 나중에 실행할 수 있어"
                              " 이제부터 아무 명령도 보내지 않는다. 컨트롤러 전원을 껐다 켜고 다시 띄운다 (arm.md)" % line)
        self.verify()

    def stopped(self):
        """명령을 막아 둔 상태면 알리고 True."""
        if self.halted:
            self.term.say("명령을 막아 두었다. 컨트롤러 전원을 껐다 켜고 다시 띄운다")
        return self.halted

    def verify(self):
        """컨트롤러는 명령에 ok도 답하지 않는다. 그래서 상태의 자리·흡착 값이 바뀌었는지로 받았는지 본다."""
        c = self.check
        if c is None or self.status is None or c["arm"] != self.arm.name:
            return
        if self.status["state"] in ("Run", "Home"):
            self.check = None   # 움직이기 시작했다
            return
        if time.time() < c["at"]:
            return
        self.check = None
        now = self.status[c["field"]]
        if isinstance(now, dict):
            same = max(abs(now[k] - c["before"][k]) for k in now) < 0.05
        elif isinstance(now, str):
            same = now == c["before"]
        else:
            same = abs(now - c["before"]) < 0.05
        if same:
            self.term.say("%s: 보냈는데 상태가 그대로다. 컨트롤러가 명령을 받지 않았거나 이 팔이 이 포트에 없다"
                          " (arm.md의 명령이 안 먹을 때)" % c["what"])

    def ready(self, arm=None):
        """이동을 보내도 되면 None, 아니면 이유."""
        status = self.status if arm is None else arm.status()
        if status is None:
            return "팔이 답하지 않는다"
        if status["state"] == "Alarm":
            return "Alarm이다. 팔 주변을 비우고 h → y로 원점 복귀부터 한다"
        if status["state"] == "Hold":
            return ("Hold(일시 정지)다. 이때 보낸 명령은 쌓였다가 풀리는 순간 실행되니 보내지 않는다."
                    " u로 일시 정지를 푼다(쌓인 명령이 실행된다)")
        if status["state"] in mb.BLOCKED:
            return "%s 중이라 받지 않는다" % status["state"]
        if status["state"] != "Idle" or time.time() < self.busy_until:
            return ""   # 움직이는 중. 키를 누르고 있을 때마다 알리지 않는다
        return None

    def sent(self, what, field=None, moving=True):
        """보냈다고 알리고, field(pose·d·pump)가 바뀌는지 CHECK_SEC 뒤에 본다."""
        if moving:
            self.busy_until = time.time() + GRACE_SEC
        if field is not None and self.status is not None:
            self.check = {"at": time.time() + CHECK_SEC, "what": what, "field": field,
                          "before": self.status[field], "arm": self.arm.name}
        if moving and self.status is not None:
            self.status = dict(self.status, state="Run")
        self.term.say("보냄 %s" % what)

    def jog(self, key):
        if self.stopped():
            return
        why = self.ready()
        if why is not None:
            if why:
                self.term.say(why)
            return
        sx, sy, sz, sc = JOG[key]
        dz = sz * self.step
        why = jog_z_refusal(self.cfg, self.arm.name, self.status["pose"]["z"], dz)
        if why:
            self.term.say(why)
            return
        self.arm.jog(sx * self.step, sy * self.step, dz, sc * self.step, self.cfg["feed_mm_min"])
        axis = "XYZC"[[sx, sy, sz, sc].index(next(v for v in (sx, sy, sz, sc) if v))]
        self.sent("%s %s%g" % (axis, "+" if sx + sy + sz + sc > 0 else "-", self.step), "pose")

    def jog_joint(self, sign):
        """관절 모드에서 고른 관절을 한 칸(°) 돌린다. 끝점 Z를 미리 알 수 없어 z_min_mm은 보지 않는다."""
        if self.stopped():
            return
        why = self.ready()
        if why is not None:
            if why:
                self.term.say(why)
            return
        feed = self.cfg.get("joint_feed_deg_min") or mb.DEFAULT_CONFIG["joint_feed_deg_min"]
        self.arm.jog_joint(self.joint, sign * self.step, feed)
        self.sent("J%d %s%g°" % (self.joint, "+" if sign > 0 else "-", self.step), "joints")

    def joint_key(self, key):
        """관절 모드의 키. 처리했으면 True."""
        if key in ("w", "s"):
            self.jog_joint(1 if key == "w" else -1)
        elif key in JOG:
            self.term.say("관절 모드다. 1~6으로 관절을 고르고 w s로 돌린다. 직교 이동은 j로 돌아간다")
        elif key.isdigit():
            if 1 <= int(key) <= 6:
                self.joint = int(key)
                self.term.say("J%d를 고름. w +, s -" % self.joint)
            else:
                self.term.say("관절은 1~6이다")
        else:
            return False
        return True

    def toggle_joint_mode(self):
        self.joint_mode = not self.joint_mode
        if self.joint_mode:
            self.term.say("관절 모드: 1~6 관절 고르기, w s로 +/- 돌리기, + - 한 칸(°). Z 하한은 미리 따지지 못하니"
                          " 작은 칸으로 보면서 돌린다. j로 직교 모드")
        else:
            self.term.say("직교 모드: w s a d r f z c로 X Y Z C")

    def home_blocked(self):
        """원점 복귀를 보내면 안 되면 이유. Alarm은 원점 복귀로 푸는 것이라 막지 않는다.
        Hold 중에 보낸 원점 복귀는 쌓였다가 일시 정지가 풀리는 순간 팔을 움직인다(2026-12-03)."""
        if self.status is None:
            return "팔이 답하지 않는다"
        if self.status["state"] == "Hold":
            return ("Hold(일시 정지)다. 이때 보낸 원점 복귀는 쌓였다가 풀리는 순간 팔을 움직이니 보내지 않는다."
                    " u로 일시 정지를 푼다(쌓인 명령이 실행된다)")
        if self.status["state"] == "Home":
            return "이미 원점 복귀 중이다"
        return None

    def pump_blocked(self):
        """흡착을 보내면 안 되면 알리고 True. 흡착도 이동처럼 Hold 중에는 쌓였다가 늦게 실행된다."""
        if self.stopped():
            return True
        if self.status is None:
            self.term.say("팔이 답하지 않는다")
            return True
        if self.status["state"] in mb.BLOCKED:
            self.term.say(self.ready())
            return True
        return False

    def toggle_pump(self):
        if self.pump_blocked():
            return
        mode = "off" if self.status["pump"] else "on"
        self.arm.pump(mode)
        self.blow_off_at = None
        self.sent("흡착 %s" % ("끄기" if mode == "off" else "켜기"), "pump", moving=False)

    def blow(self):
        if self.pump_blocked():
            return
        self.arm.pump("blow")
        self.blow_off_at = time.time() + BLOW_SEC
        self.term.say("불어서 놓는다")

    def belt(self, mm):
        """벨트(D축)는 늘 지금 고른 팔의 컨트롤러로 보낸다."""
        if self.stopped():
            return
        why = self.ready()
        if why is not None:
            if why:
                self.term.say("벨트: %s" % why)
            return
        self.arm.belt(mm)
        self.sent("벨트 %+g mm" % mm, "d")

    def save_here(self):
        if self.status is None:
            self.term.say("팔이 답하지 않아 자리를 읽지 못했다")
            return
        name = self.term.ask("자리 이름 (예: pick, rework, ship-red): ")
        if not name or not name.strip():
            return
        name = name.strip()
        if name in load_poses().get(self.arm.name, {}):
            answer = self.term.ask("%s는 이미 있다. 덮어쓰려면 y: " % name)
            if (answer or "").strip().lower() != "y":
                return
        # 옆 칸도 같은 파일에 쓴다. 쓰기 직전에 다시 읽고 이 팔의 이 자리만 고쳐 옆 칸 것을 지우지 않는다.
        poses = load_poses()
        mine = poses.setdefault(self.arm.name, {})
        mine[name], notes = resave_entry(mine.get(name), {
            "pose": self.status["pose"], "joints": self.status["joints"], "d": self.status["d"],
            "time": datetime.now().astimezone().isoformat(timespec="seconds")})
        save_poses(poses)
        p = self.status["pose"]
        self.term.say("저장 %s/%s  X %.2f Y %.2f Z %.2f C %.2f" % (self.arm.name, name, p["x"], p["y"], p["z"], p["c"]))
        for note in notes:
            self.term.say("  " + note)

    def list_poses(self):
        mine = load_poses().get(self.arm.name, {})
        if not mine:
            self.term.say("%s에 저장한 자리가 없다" % self.arm.name)
            return
        for name, rec in mine.items():
            p = rec["pose"]
            self.term.say("  %-12s X %7.2f Y %7.2f Z %7.2f C %7.2f" % (name, p["x"], p["y"], p["z"], p["c"]))

    def goto(self):
        if self.stopped():
            return
        safe_z = mb.arm_setting(self.cfg, self.arm.name, "safe_z_mm")
        if safe_z is None:
            self.term.say("안전 높이가 없다. 부품과 벨트 위로 지나갈 높이에 팔을 두고 t를 누른다")
            return
        why = self.ready()
        if why is not None:
            self.term.say(why or "팔이 움직이는 중이다")
            return
        mine = load_poses().get(self.arm.name, {})
        if not mine:
            self.term.say("%s에 저장한 자리가 없다" % self.arm.name)
            return
        name = self.term.ask("갈 자리 (%s): " % ", ".join(mine))
        if not name or name.strip() not in mine:
            if name and name.strip():
                self.term.say("그런 자리가 없다: %s" % name.strip())
            return
        target = mine[name.strip()]["pose"]
        here = self.status["pose"]
        # 올라가서 → 목표 위로 옮기고 → 내려간다. 목표가 안전 높이보다 높으면 그 높이로 지나간다.
        # 자리 이름도 넘긴다. --ros에서는 노드가 그 자리의 벨트 표시를 보고, 다른 컨트롤러의 벨트 위면
        # 내려가지 않고 안전 높이에서 멈춘다(그 벨트가 돌 수 있다).
        if not self.arm.goto(target, safe_z, self.cfg["feed_mm_min"], name=name.strip()):
            self.term.say("팔 자리를 읽지 못해 가지 않는다")
            return
        # 이미 그 자리에 있으면 자리가 안 바뀌는 게 맞으니 반영 여부를 보지 않는다.
        far = max(abs(target[k] - here[k]) for k in target) >= 0.05
        self.sent("%s로 가기" % name.strip(), "pose" if far else None)

    def set_safe_z(self):
        if self.status is None:
            self.term.say("팔이 답하지 않는다")
            return
        z = round(self.status["pose"]["z"], 1)
        z_max = mb.arm_setting(self.cfg, self.arm.name, "travel_max_mm")
        if z_max is not None and z > z_max:
            self.term.say("Z %.1f mm는 위 조명 아래 상한 %.1f mm보다 높아 안전 높이로 쓰지 않는다. "
                          "그 아래로 내려 t를 누른다(config/arms.json의 travel_max_mm)" % (z, z_max))
            return
        fresh = copy.deepcopy(mb.load_config())
        fresh.setdefault("arms", {}).setdefault(self.arm.name, {})["safe_z_mm"] = z
        mb.save_config(fresh)
        self.cfg.setdefault("arms", {}).setdefault(self.arm.name, {})["safe_z_mm"] = z
        self.term.say("%s의 안전 높이 Z %.1f mm로 정했다 (config/arms.json)" % (self.arm.name, z))

    def on_key(self, key):
        """키 하나를 처리한다. 끝내야 하면 False."""
        if self.asking:
            what, self.asking = self.asking, None
            if key != "y":
                self.term.say("%s 취소" % ("원점 복귀" if what == "home" else "일시 정지 풀기"))
            elif what == "home":
                why = self.home_blocked()
                if why:
                    self.term.say(why)
                elif not self.stopped():
                    self.arm.home()
                    self.sent("원점 복귀")
            elif self.status is not None and self.status["state"] == "Hold" and not self.stopped():
                self.arm.resume()
                # 풀리면 상태가 Hold에서 바뀐다. 1.5초 뒤에도 Hold면 알린다.
                self.sent("일시 정지 풀기", "state")
            return True
        if key == "j":
            self.toggle_joint_mode()
        elif self.joint_mode and self.joint_key(key):
            pass
        elif key in JOG:
            self.jog(key)
        elif key in ("+", "="):
            self.step = STEPS[min(STEPS.index(self.step) + 1, len(STEPS) - 1)]
        elif key == "-":
            self.step = STEPS[max(STEPS.index(self.step) - 1, 0)]
        elif key.isdigit() and self.only:
            self.term.say("이 칸은 %s만 조종한다. 다른 팔은 옆 칸에서 다룬다" % self.arm.name)
        elif key.isdigit() and 1 <= int(key) <= len(self.order):
            self.arm = self.arms[self.order[int(key) - 1]]
            self.status = None
            self.term.say("%s: %s" % (self.arm.name, self.arm.label))
        elif key.isdigit():
            self.term.say("%s번 팔이 없다. config/arms.json의 팔: %s (arm.md의 컨트롤러가 둘일 때)" % (
                key, ", ".join("%d %s" % (i + 1, n) for i, n in enumerate(self.order))))
        elif key == "p":
            self.toggle_pump()
        elif key == "b":
            self.blow()
        elif key == ",":
            self.belt(-BELT_STEP)
        elif key == ".":
            self.belt(BELT_STEP)
        elif key == " ":
            self.save_here()
        elif key == "g":
            self.goto()
        elif key == "l":
            self.list_poses()
        elif key == "t":
            self.set_safe_z()
        elif key == "h":
            why = self.home_blocked()
            if why:
                self.term.say(why)
            else:
                self.asking = "home"
                self.term.say("원점 복귀: 팔 전체가 움직인다. 주변이 비었으면 y, 아니면 아무 키")
        elif key == "u":
            if self.status is None:
                self.term.say("팔이 답하지 않는다")
            elif self.status["state"] != "Hold":
                self.term.say("%s 상태다. 일시 정지(Hold)일 때만 푼다" % self.status["state"])
            elif not self.stopped():
                self.asking = "resume"
                self.term.say("일시 정지를 푼다. 쌓여 있던 명령(원점 복귀·이동·흡착)이 바로 실행될 수 있다."
                              " 팔 주변이 비었으면 y, 아니면 아무 키")
        elif key == "?":
            self.term.say(HELP)
        elif key == "q":
            return False
        return True

    def arm_text(self):
        """상태 줄의 팔 부분. 관절 모드면 관절 각도를, 아니면 직교 좌표를 보인다."""
        if self.status is None:
            return "답없음"
        return compact_joints(self.status, self.joint) if self.joint_mode else compact(self.status)

    def status_line(self):
        if shutil.get_terminal_size().columns < 70:
            return self.short_status()
        safe = mb.arm_setting(self.cfg, self.arm.name, "safe_z_mm")
        head = "%s | " % self.arm.name
        tail = " | 칸 %g%s | 안전 Z %s" % (self.step, "°" if self.joint_mode else "", "-" if safe is None else "%g" % safe)
        if self.halted:
            tail += " | 명령 막음(전원 껐다 켜기)"
        if self.status is None:
            return head + "답 없음" + tail
        if self.joint_mode:
            return head + "관절 " + self.arm_text() + tail
        return head + mb.describe(self.status) + tail

    def short_status(self):
        """좁은 칸(두 팔을 나란히 띄울 때)의 상태 줄."""
        text = "%s %s 칸%g" % (self.arm.name, self.arm_text(), self.step)
        if self.halted:
            text += " 명령막음"
        return text


def port_text(ref):
    """설명 칸에 보일 컨트롤러 자리. 장치 이름을 config/devices.json에서 풀어 USB 자리와 연결 여부를 보인다."""
    try:
        port = devices.resolve("controller", ref)
    except devices.DeviceError as exc:
        return "못 정함 (%s)" % exc
    m = re.search(r"usb-\d+:([\d.]+):", port)
    where = "USB %s" % m.group(1) if m else port
    return where if Path(port).exists() else where + " (지금 없음)"


def compact(status):
    p = status["pose"]
    return "%s X%.1f Y%.1f Z%.1f C%.0f 흡착%s" % (
        status["state"], p["x"], p["y"], p["z"], p["c"], "켬" if status["pump"] else "끔")


def compact_joints(status, selected):
    """관절 모드 상태. 고른 관절은 [ ]로 감싼다. 관절로 움직이면 Z가 같이 바뀌어 Z도 보인다."""
    j = status["joints"]
    parts = []
    for i in range(1, 7):
        text = "J%d %.1f" % (i, j["J%d" % i])
        parts.append("[%s]" % text if i == selected else text)
    return "%s %s Z%.1f 흡착%s" % (status["state"], " ".join(parts), status["pose"]["z"],
                                 "켬" if status["pump"] else "끔")


def print_keys():
    """키 설명, 안전 높이, 저장한 자리를 보인다. 포트를 열지 않는다. arm.sh 설명 칸이 1초마다 부른다."""
    print("키 (한/영은 영문으로, 키는 조종 칸에서 누른다)")
    # 한글 "스페이스"는 두 칸씩 차지해서 글자 수로 맞추면 줄이 어긋난다. 보이는 폭으로 맞춘다.
    cells = ["  %s%s%s" % (k, " " * max(10 - width(k), 1), text) for k, _, text in KEY_HELP]
    col = max(width(c) for c in cells) + 2
    if shutil.get_terminal_size().columns >= 2 * col:
        # 넓은 칸(위쪽 가로 칸)이면 두 줄로 나눠 높이를 줄인다.
        half = (len(cells) + 1) // 2
        for left, right in zip(cells[:half], cells[half:] + [""]):
            print(left + " " * (col - width(left)) + right)
    else:
        for c in cells:
            print(c)
    cfg = mb.load_config()
    show = lambda v: "-" if v is None else "%g mm" % v
    print()
    for i, (name, a) in enumerate(cfg["arms"].items(), 1):
        ref = a.get("controller") or cfg["port"]
        print("팔 %d  %-5s %s → %s" % (i, name, ref, port_text(ref)))
    for name in cfg["arms"]:
        print("%-5s 안전 높이 %s   하한 Z %s" % (name, show(mb.arm_setting(cfg, name, "safe_z_mm")),
                                              show(mb.arm_setting(cfg, name, "z_min_mm"))))
    print("속도 %s mm/min" % cfg.get("feed_mm_min"))
    print()
    poses = load_poses()
    if not poses:
        print("저장한 자리 없음")
    for arm, mine in poses.items():
        print("저장한 자리 %s" % arm)
        for name, rec in mine.items():
            p = rec["pose"]
            print("  %-10s X %7.2f Y %7.2f Z %7.2f C %7.2f" % (name, p["x"], p["y"], p["z"], p["c"]))
    return 0


def wait_for_node(arm, timeout=NODE_WAIT_SEC):
    """--ros에서 컨트롤러 노드의 상태가 오는지 본다. timeout 안에 안 오면 False."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if arm.status() is not None:
            return True
        time.sleep(0.05)
    return arm.status() is not None


def main():
    ap = argparse.ArgumentParser(description="키보드로 Mirobot 조종·자리 저장")
    ap.add_argument("--arm", help="처음 조종할 팔 이름. 없으면 config/arms.json의 첫 팔")
    ap.add_argument("--keys", action="store_true", help="키 설명과 저장한 자리만 보이고 끝낸다")
    ap.add_argument("--only", action="store_true", help="--arm의 팔과 그 컨트롤러만 연다. 팔마다 칸을 따로 띄울 때")
    ap.add_argument("--ros", action="store_true", help="포트 대신 cell.sh로 띄운 컨트롤러 노드를 거친다")
    args = ap.parse_args()
    if args.keys:
        return print_keys()
    if not sys.stdin.isatty():
        print("키 입력을 받을 터미널이 없다. 터미널에서 직접 실행한다")
        return 1
    cfg = mb.load_config()
    if not mb.ARMS_CONFIG.exists():
        mb.save_config(cfg)
        print("팔 설정을 만들었다: %s  두 번째 팔은 python3 mirobot.py probe로 주소를 찾아 더한다" % mb.ARMS_CONFIG)
    start = args.arm or next(iter(cfg["arms"]))
    if start not in cfg["arms"]:
        print("그런 팔이 없다: %s (%s)" % (start, ", ".join(cfg["arms"])))
        return 1
    link = None
    if args.ros:
        from arm_ros import open_ros_arms
        link, arms = open_ros_arms(cfg, only=start if args.only else None)
        ctrls = {}
        if not wait_for_node(arms[start]):
            print("컨트롤러 노드가 없다. cell.sh로 띄웠는지 본다")
            link.close()
            return 1
    else:
        try:
            ctrls, arms = mb.open_arms(cfg, only=start if args.only else None)
        except serial.SerialException as exc:
            hint = " (라인이나 다른 프로그램이 포트를 쓰고 있으면 끈다)" if any(w in str(exc).lower() for w in ("busy", "lock")) else ""
            print("포트를 열지 못했다: %s%s" % (exc, hint))
            return 1
    with Terminal() as term:
        tele = Teleop(cfg, arms, start, term, only=args.only)
        for port, ctrl in ctrls.items():
            term.say("컨트롤러 %s: %s" % (port, ", ".join(n for n, a in arms.items() if a.ctrl is ctrl)))
        if args.ros:
            term.say("컨트롤러 노드를 거친다 (cell.sh)")
        if args.only:
            term.say("%s 전용 칸. 키 설명은 설명 칸에 있다" % start)
        else:
            term.say(HELP)
        next_poll = 0.0
        try:
            while True:
                now = time.time()
                if now >= next_poll:
                    tele.poll()
                    next_poll = now + POLL_SEC
                if tele.blow_off_at is not None and now >= tele.blow_off_at:
                    tele.arm.pump("off")
                    tele.blow_off_at = None
                term.show(tele.status_line())
                key = term.key(0.02)
                if key and not tele.on_key(key):
                    break
        except KeyboardInterrupt:
            pass
        except serial.SerialException as exc:
            # 같은 포트를 다른 프로그램(라인, probe 등)이 함께 열면 읽기가 끊긴다.
            term.say("포트 오류로 끝낸다: %s" % exc)
            term.say("USB가 빠졌거나 다른 프로그램이 같은 포트를 열었다. 그 프로그램을 끄고 다시 띄운다")
        finally:
            if tele.status is not None and tele.status["pump"]:
                term.say("흡착이 켜진 채로 끝낸다. 부품을 들고 있으면 조심한다")
            for ctrl in ctrls.values():
                ctrl.ser.close()
            if link is not None:
                link.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
