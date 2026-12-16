#!/usr/bin/env python3
# WLKATA Mirobot을 다기능 컨트롤러 USB로 움직인다. 벨트(D축)와 같은 포트다.
# 포트는 한 프로그램만 열 수 있다. 라인(conveyor_node.py, giro_line.sh)이 돌 때는 쓰지 않는다.
#
#   python3 mirobot.py probe              # 어느 주소의 팔이 답하는지 본다. 팔을 움직이지 않는다
#   python3 mirobot.py status             # config/arms.json의 팔마다 상태 한 줄
#
# 명령은 WLKATA 공식 SDK(wlkatapython, MIT)의 Mirobot_UART를 따른다.
#   상태          ?
#   원점 복귀     $H                          conveyor.py가 이 셀에서 써 온 명령이다
#   일시 정지 풀기 ~                           줄바꿈 없이 한 글자. 쌓인 명령이 바로 실행된다
#   흡착          M3 S1000, 불기 M3 S500, 끄기 M3 S0
#   직교 이동     M20 G90|G91 G00|G01 X Y Z A B C F    X Y Z는 mm, A B C는 끝단 회전(°)
#   관절 이동     M21 G90|G91 G00|G01 X Y Z A B C F    X Y Z A B C가 관절 1~6 각도(°)
#   7축(벨트)     M21 G91 G01 D F
# 다기능 컨트롤러 USB(115200)로 붙은 팔은 접두어 없이 부른다. 이 셀의 USB 연결에서 "@주소"를 붙이면
# E100 오류가 났다(arm.md). 컨트롤러가 둘이면 arms.json의 팔마다 controller(devices.json 이름)를 적는다.
#
# 상태 줄의 Angle(ABCDXYZ)는 A B C D X Y Z 순서다. 관절로는 J4 J5 J6, 7축, J1 J2 J3이다.

import argparse
import json
import re
import sys
import threading
import time
from pathlib import Path

import serial

from conveyor import EXBOX_BAUD, EXBOX_MOVE_FEED, find_belt_port

ROOT = Path(__file__).resolve().parent
ARMS_CONFIG = ROOT / "config" / "arms.json"
NUM = r"([-\d.]+)"
STATUS_RE = re.compile(
    r"<(\w+),Angle\(ABCDXYZ\):" + ",".join([NUM] * 7) +
    r",Cartesian coordinate\(XYZ RxRyRz\):" + ",".join([NUM] * 6) +
    r",Pump PWM:" + NUM + r",Valve PWM:" + NUM)
PUMP = {"on": "M3 S1000", "blow": "M3 S500", "off": "M3 S0"}
# 관절 이동(M21)에서 관절 1~6을 부르는 글자다. 공식 SDK의 writeangle과 같다.
JOINT_AXES = ("X", "Y", "Z", "A", "B", "C")
# 원점 복귀 전(Alarm), 일시 정지(Hold), 원점 복귀 중(Home)에는 이동을 보내지 않는다.
BLOCKED = ("Alarm", "Hold", "Home")
# 팔 설정 파일이 없을 때 쓰는 값. 접두어 없이 부르는 팔 하나다.
DEFAULT_CONFIG = {
    "port": "auto",
    "baud": EXBOX_BAUD,
    "arms": {"arm1": {"controller": "ctrl1", "address": None, "label": "벨트1 D축이 붙은 컨트롤러의 팔"}},
    "feed_mm_min": 2000,
    # 관절 하나씩 움직일 때의 속도(°/min). 처음 쓰는 명령이라 느리게 둔다.
    "joint_feed_deg_min": 600,
    "z_min_mm": None,
    "safe_z_mm": None,
}


def parse_status(line):
    """상태 줄을 사전으로 푼다. 상태 줄이 아니면 None이다."""
    m = STATUS_RE.match(line)
    if not m:
        return None
    try:
        v = [float(x) for x in m.groups()[1:]]
    except ValueError:
        # USB 오류로 깨진 줄(674.4.18 같은 숫자)은 상태 줄이 아닌 것으로 본다. 2026-12-15 셀이 여기서 float 변환에
        # 터져 "내부 오류로 포트를 놓는다"로 컨트롤러를 끊긴 것으로 뒀다. 다음 상태 줄이 곧 온다.
        return None
    a, b, c, d, x, y, z = v[0:7]
    return {"state": m.group(1),
            "joints": {"J1": x, "J2": y, "J3": z, "J4": a, "J5": b, "J6": c},
            "d": d,
            "pose": dict(zip(("x", "y", "z", "a", "b", "c"), v[7:13])),
            "pump": int(v[13])}


def arm_setting(cfg, arm, key, default=None):
    """팔 칸의 값, 없으면 맨 위 값, 그것도 없으면 default. None이 아닌 첫 값을 쓴다."""
    for value in (cfg.get("arms", {}).get(arm, {}).get(key), cfg.get(key)):
        if value is not None:
            return value
    return default


def arm_for_controller(cfg, controller):
    """controller가 그 이름인 첫 팔의 이름. 없으면 None이다."""
    for name, a in cfg.get("arms", {}).items():
        if a.get("controller") == controller:
            return name
    return None


def load_config(path=None):
    path = path or ARMS_CONFIG
    if not path.exists():
        return dict(DEFAULT_CONFIG)
    with open(path, encoding="utf-8") as f:
        return dict(DEFAULT_CONFIG, **json.load(f))


def save_config(cfg, path=None):
    path = path or ARMS_CONFIG
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(cfg, f, ensure_ascii=False, indent=2)
        f.write("\n")


def open_serial(port, baud):
    # exclusive=True는 포트에 flock 잠금을 건다. 우리 도구끼리는 두 번째가 열리지 않고 오류가 난다.
    return serial.Serial(port, baud, timeout=0.02, exclusive=True)


class Controller:
    """다기능 컨트롤러 포트 하나. 여러 팔이 이 포트를 같이 쓴다.
    답에는 어느 팔의 답인지 적혀 있지 않아서, 상태는 한 팔씩 묻고 그 답을 기다린다."""

    def __init__(self, ser):
        self.ser = ser
        self.lock = threading.Lock()
        self.buf = b""
        self.messages = []   # 상태 줄과 ok가 아닌 줄. 오류나 원점 복귀 안내가 여기 쌓인다

    def send(self, address, command):
        prefix = "" if address is None else "@%d" % address
        with self.lock:
            self.ser.write((prefix + command + "\r\n").encode("utf-8"))

    def send_raw(self, address, data):
        """줄바꿈 없이 보낸다. ~ 같은 즉시 명령은 한 글자만 보낸다."""
        prefix = "" if address is None else "@%d" % address
        with self.lock:
            self.ser.write((prefix + data).encode("utf-8"))

    def _lines(self):
        self.buf += self.ser.read(4096)
        *lines, self.buf = self.buf.split(b"\n")
        return [raw.decode("utf-8", "replace").strip() for raw in lines]

    def query(self, address, timeout=0.5):
        """상태를 묻고 답을 사전으로 돌려준다. 답이 없으면 None이다."""
        self.drain()
        self.send(address, "?")
        deadline = time.time() + timeout
        while time.time() < deadline:
            for line in self._lines():
                status = parse_status(line)
                if status is not None:
                    return status
                if line and line != "ok":
                    self.messages.append(line)
        return None

    def drain(self):
        for line in self._lines():
            if line and line != "ok" and parse_status(line) is None:
                self.messages.append(line)

    def pop_messages(self):
        out, self.messages = self.messages, []
        return out


class Arm:
    def __init__(self, ctrl, name, address, label=""):
        self.ctrl = ctrl
        self.name = name
        self.address = address
        self.label = label

    def send(self, command):
        self.ctrl.send(self.address, command)

    def status(self):
        return self.ctrl.query(self.address)

    def jog(self, dx=0.0, dy=0.0, dz=0.0, dc=0.0, feed=2000):
        # 상대 이동이다. A, B는 0으로 두어 흡착컵이 아래를 본 채로 움직인다.
        self.send("M20 G91 G01 X%.2f Y%.2f Z%.2f A0 B0 C%.2f F%d" % (dx, dy, dz, dc, feed))

    def jog_joint(self, joint, deg, feed=600):
        # 관절 하나(1~6)를 deg만큼 상대로 돌린다. 다른 관절은 그대로다.
        self.send("M21 G91 G01 %s%.2f F%d" % (JOINT_AXES[joint - 1], deg, feed))

    def move_to(self, pose, feed=2000):
        self.send("M20 G90 G01 X%.2f Y%.2f Z%.2f A%.2f B%.2f C%.2f F%d" % (
            pose["x"], pose["y"], pose["z"], pose["a"], pose["b"], pose["c"], feed))

    def goto(self, target, safe_z, feed, name=None):
        """지금 자리에서 safe_z까지 올라 → 목표 위로 → 내려간다. 지금 자리를 못 읽으면 보내지 않고 False다.
        name(저장한 자리 이름)은 ROS 쪽 RosArm.goto와 모양을 맞추려고 받기만 하고 쓰지 않는다."""
        status = self.status()
        if status is None:
            return False
        here = dict(status["pose"])
        self.move_to(dict(here, z=max(here["z"], safe_z)), feed)
        self.move_to(dict(target, z=max(target["z"], safe_z)), feed)
        self.move_to(target, feed)
        return True

    def pump(self, mode):
        self.send(PUMP[mode])

    def home(self):
        self.send("$H")

    def resume(self):
        """USB 쪽 일시 정지(Hold)를 푼다. 쌓여 있던 명령이 바로 실행되니 부르는 쪽에서 확인을 받는다.
        2026-11-26 이 셀에서 ~ 한 글자로 Hold가 Idle로 바뀌었다(arm.md)."""
        self.ctrl.send_raw(self.address, "~")

    def belt(self, mm, feed=EXBOX_MOVE_FEED):
        self.send("M21 G91 G01 D%.2f F%d" % (mm, feed))


def open_arms(cfg, only=None):
    """({포트: Controller}, {이름: Arm})을 돌려준다.
    팔마다 controller(devices.json의 컨트롤러 이름이나 경로)를 적을 수 있다. 없으면 맨 위 port를 쓴다.
    같은 포트의 팔은 컨트롤러 하나를 같이 쓴다. only를 주면 그 팔과 그 컨트롤러만 연다."""
    ctrls, arms = {}, {}
    for name, a in cfg["arms"].items():
        if only is not None and name != only:
            continue
        port = find_belt_port(a.get("controller") or cfg["port"])
        if port not in ctrls:
            ctrls[port] = Controller(open_serial(port, cfg["baud"]))
        arms[name] = Arm(ctrls[port], name, a.get("address"), a.get("label", ""))
    return ctrls, arms


def describe(status):
    p = status["pose"]
    return "%-5s X %7.2f Y %7.2f Z %7.2f C %7.2f  흡착 %s" % (
        status["state"], p["x"], p["y"], p["z"], p["c"], "켬" if status["pump"] else "끔")


def probe(args, cfg):
    port = find_belt_port(args.port)
    ctrl = Controller(open_serial(port, args.baud))
    print("포트 %s, %d bps. 상태(?)만 묻고 팔은 움직이지 않는다" % (port, args.baud))
    found = []
    states = set()
    for address in [None] + list(range(args.first, args.last + 1)):
        status = ctrl.query(address, timeout=args.timeout)
        name = "접두어 없음" if address is None else "@%d" % address
        if status is None:
            print("  %-10s 답 없음" % name)
        else:
            found.append(address)
            states.add(status["state"])
            print("  %-10s %s" % (name, describe(status)))
    for line in ctrl.pop_messages():
        print("  컨트롤러: %s" % line)
    ctrl.ser.close()
    if not found:
        print("답한 팔이 없다. 컨트롤러 전원과 USB, --baud를 확인한다")
        return 1
    # 접두어 없이 보낸 ?에 다기능 컨트롤러가 한 팔 대신 답하는지, 주소마다 다른 팔이 답하는지는
    # 위치 값으로 가린다. 두 팔을 다른 자세로 둔 뒤 돌리면 구별된다.
    print("답한 주소: %s" % ", ".join("접두어 없음" if a is None else "@%d" % a for a in found))
    print("config/arms.json의 arms에 팔마다 address를 적는다. 접두어 없음은 null이다")
    if "Hold" in states:
        print("Hold(일시 정지)다. 이때 보낸 명령은 쌓였다가 풀리는 순간 실행된다."
              " 컨트롤러에서 일시 정지를 풀고 다시 probe 한다. 그 전에는 명령을 보내지 않는다")
    if "Alarm" in states:
        print("Alarm이다. 팔 주변을 비우고 모듈 OK 키를 2초 눌러 원점 복귀를 한다")
    return 0


def show_status(args, cfg):
    ctrls, arms = open_arms(cfg)
    for name, arm in arms.items():
        status = arm.status()
        print("%-6s %s" % (name, "답 없음" if status is None else describe(status)))
    for port, ctrl in ctrls.items():
        for line in ctrl.pop_messages():
            print("컨트롤러 %s: %s" % (port, line))
        ctrl.ser.close()
    return 0


HOME_CMDS = {"sim": "$H", "seq": "$HH"}   # 프로토콜 v1.1: $H 모든 축 한꺼번에, $HH 축을 하나씩 차례로


def home_arm(args, cfg):
    """한 팔에 원점 복귀를 보내고, 끝날 때까지 상태와 컨트롤러 줄(경보 글 포함)을 찍는다. 셀은 닫고 쓴다.
    2026-12-15 arm1이 팔·컨트롤러를 바꿔도 원점 복귀($H, 한꺼번에) 때 A101 hard limit을 냈다. 낮춘 위 조명 아래에서
    한꺼번에 움직이다 걸리는지 가르려고, 축을 하나씩 도는 $HH도 보낼 수 있게 한다."""
    arm = cfg["arms"].get(args.arm)
    if arm is None:
        print("config/arms.json에 %s가 없다" % args.arm, file=sys.stderr)
        return 1
    port = find_belt_port(arm.get("controller") or cfg["port"])
    address = arm.get("address")
    ctrl = Controller(open_serial(port, args.baud))
    try:
        before = ctrl.query(address, timeout=1.0)
        print("%s 포트 %s, 시작 상태: %s" % (args.arm, port, "답 없음" if before is None else describe(before)))
        for line in ctrl.pop_messages():
            print("  컨트롤러: %s" % line)
        if before is None:
            print("팔이 답하지 않아 보내지 않는다. 컨트롤러 전원을 껐다 켠다")
            return 1
        cmd = HOME_CMDS[args.mode]
        print("보냄 %s (%s). 팔 옆에서 보고, 이상하면 정지 버튼" % (
            cmd, "축을 하나씩 차례로" if args.mode == "seq" else "모든 축을 한꺼번에"))
        ctrl.send(address, cmd)
        t0, last, moved = time.time(), None, False
        while time.time() - t0 < args.timeout:
            time.sleep(0.5)
            status = ctrl.query(address, timeout=0.5)
            for line in ctrl.pop_messages():
                print("  %5.1f초  컨트롤러: %s" % (time.time() - t0, line))
            text = "답 없음" if status is None else describe(status)
            if text != last:
                print("  %5.1f초  %s" % (time.time() - t0, text))
                last = text
            if status is None:
                continue
            if status["state"] in ("Home", "Run"):
                moved = True
            elif status["state"] == "Alarm" and time.time() - t0 > 2.0:
                print("Alarm으로 끝났다. 위 컨트롤러 줄이 경보 글이다")
                return 1
            elif status["state"] == "Idle" and (moved or time.time() - t0 > 5.0):
                print("원점 복귀 끝")
                return 0
        print("%.0f초 안에 끝나지 않았다" % args.timeout)
        return 1
    finally:
        ctrl.ser.close()


SETTING_RE = re.compile(r"^\$(\d+)\s*=\s*(-?[\d.]+)")


def parse_settings(lines):
    """$$ 답 줄에서 {번호: 값}."""
    out = {}
    for line in lines:
        m = SETTING_RE.match(line.strip())
        if m:
            out[int(m.group(1))] = float(m.group(2))
    return out


def parse_wanted(items):
    """["$110=6000", …] → {110: 6000.0}. 모양이 틀리면 ValueError."""
    out = {}
    for item in items:
        m = SETTING_RE.match(item.strip())
        if not m:
            raise ValueError("설정은 $번호=값 모양이다: %r" % item)
        out[int(m.group(1))] = float(m.group(2))
    return out


def settings_plan(current, wanted):
    """바꿀 것만 [(번호, 지금 값, 새 값)]. 팔이 모르는 번호는 ValueError(오타로 엉뚱한 설정을 쓰지 않게)."""
    plan = []
    for key in sorted(wanted):
        if key not in current:
            raise ValueError("$%d은 이 팔의 $$에 없다" % key)
        if abs(current[key] - wanted[key]) > 1e-6:
            plan.append((key, current[key], wanted[key]))
    return plan


def _read_settings(ctrl, address, wait):
    ctrl.drain()
    ctrl.pop_messages()
    ctrl.send(address, "$$")
    lines, end = [], time.time() + wait
    while time.time() < end:
        lines += [x for x in ctrl._lines() if x and x != "ok"]
    return lines


def write_settings(args, cfg):
    """한 팔의 설정을 바꾼다. 쓰기 전에 $$로 지금 값을 읽어 찍고, 바뀌는 것만 하나씩 쓰고, 다시 읽어 맞는지 본다.
    팔 안에 남는 값이니 사람이 정한 값만 쓴다(2026-12-15 Lee: arm1 속도·가속을 arm2 값으로 낮춤)."""
    arm = cfg["arms"].get(args.arm)
    if arm is None:
        print("config/arms.json에 %s가 없다" % args.arm, file=sys.stderr)
        return 1
    wanted = parse_wanted(args.values)
    port = find_belt_port(arm.get("controller") or cfg["port"])
    address = arm.get("address")
    ctrl = Controller(open_serial(port, args.baud))
    try:
        before = parse_settings(_read_settings(ctrl, address, args.wait))
        if not before:
            print("$$ 답이 없다. 팔이 답하는지(probe) 먼저 본다")
            return 1
        plan = settings_plan(before, wanted)
        if not plan:
            print("바꿀 것이 없다(이미 그 값)")
            return 0
        for key, old, new in plan:
            print("  $%d  %g → %g" % (key, old, new))
        if not args.yes:
            print("--yes 없이 보여 주기만 했다")
            return 0
        for key, old, new in plan:
            ctrl.drain()
            ctrl.pop_messages()
            ctrl.send(address, "$%d=%s" % (key, ("%g" % new)))
            got, end = [], time.time() + 1.5
            while time.time() < end and not got:
                got = [x for x in ctrl._lines() if x]
            print("  $%d=%g  답 %s" % (key, new, " / ".join(got) or "없음"))
            time.sleep(0.2)
        after = parse_settings(_read_settings(ctrl, address, args.wait))
        bad = [(k, after.get(k)) for k, _, new in plan if after.get(k) is None or abs(after[k] - new) > 1e-6]
        if bad:
            print("다시 읽은 값이 다르다: %s" % ", ".join("$%d=%s" % kv for kv in bad))
            return 1
        print("다시 읽어 %d개 모두 맞다. 컨트롤러 전원을 껐다 켜고 원점 복귀한다" % len(plan))
        return 0
    finally:
        ctrl.ser.close()


def show_settings(args, cfg):
    """한 팔의 설정($$)을 읽어 찍는다. 읽기만 한다($20 soft limit, $21 hard limit 등).
    2026-12-15 arm1이 원점 복귀 끝에 [Reset to continue]로 잠겨, 잘 되는 arm2와 리밋 설정을 견주려고 둔다."""
    arm = cfg["arms"].get(args.arm)
    if arm is None:
        print("config/arms.json에 %s가 없다" % args.arm, file=sys.stderr)
        return 1
    port = find_belt_port(arm.get("controller") or cfg["port"])
    ctrl = Controller(open_serial(port, args.baud))
    try:
        ctrl.drain()
        ctrl.pop_messages()
        ctrl.send(arm.get("address"), "$$")
        lines, end = [], time.time() + args.wait
        while time.time() < end:
            lines += [x for x in ctrl._lines() if x and x != "ok"]
        print("%s 포트 %s, $$ 답 %d줄" % (args.arm, port, len(lines)))
        for line in lines:
            print("  " + line)
        return 0 if lines else 1
    finally:
        ctrl.ser.close()


def main():
    ap = argparse.ArgumentParser(description="WLKATA Mirobot 상태 확인")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("probe", help="주소마다 상태를 물어 답하는 팔을 찾는다")
    p.add_argument("--port", default="auto", help="경로, devices.json의 컨트롤러 이름(ctrl1 …), auto")
    p.add_argument("--baud", type=int, default=EXBOX_BAUD)
    p.add_argument("--first", type=int, default=1)
    p.add_argument("--last", type=int, default=4)
    p.add_argument("--timeout", type=float, default=0.5)
    sub.add_parser("status", help="arms.json의 팔마다 상태 한 줄")
    h = sub.add_parser("home", help="한 팔 원점 복귀를 보내고 상태·경보 줄을 찍는다(셀은 닫고)")
    h.add_argument("arm", help="팔 이름(arm1, arm2)")
    h.add_argument("--mode", choices=sorted(HOME_CMDS), default="seq",
                   help="seq: 축을 하나씩($HH, 기본), sim: 한꺼번에($H, 셀의 h와 같음)")
    h.add_argument("--baud", type=int, default=EXBOX_BAUD)
    h.add_argument("--timeout", type=float, default=90.0)
    s = sub.add_parser("settings", help="한 팔의 설정($$)을 읽기만 한다")
    s.add_argument("arm", help="팔 이름(arm1, arm2)")
    s.add_argument("--baud", type=int, default=EXBOX_BAUD)
    s.add_argument("--wait", type=float, default=2.0, help="답을 모으는 초")
    w = sub.add_parser("set", help="한 팔의 설정을 바꾼다($번호=값 …). --yes 없이는 바뀔 것만 보인다")
    w.add_argument("arm", help="팔 이름(arm1, arm2)")
    w.add_argument("values", nargs="+", help="$110=6000 꼴")
    w.add_argument("--yes", action="store_true", help="정말 쓴다")
    w.add_argument("--baud", type=int, default=EXBOX_BAUD)
    w.add_argument("--wait", type=float, default=3.0, help="$$ 답을 모으는 초")
    args = ap.parse_args()
    cfg = load_config()
    try:
        if args.cmd == "set":
            return write_settings(args, cfg)
        if args.cmd == "home":
            return home_arm(args, cfg)
        if args.cmd == "settings":
            return show_settings(args, cfg)
        return probe(args, cfg) if args.cmd == "probe" else show_status(args, cfg)
    except serial.SerialException as exc:
        hint = " (라인이나 다른 프로그램이 포트를 쓰고 있으면 끈다)" if any(w in str(exc).lower() for w in ("busy", "lock")) else ""
        print("포트를 열지 못했다: %s%s" % (exc, hint), file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
