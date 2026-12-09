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
    v = [float(x) for x in m.groups()[1:]]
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
    args = ap.parse_args()
    cfg = load_config()
    try:
        return probe(args, cfg) if args.cmd == "probe" else show_status(args, cfg)
    except serial.SerialException as exc:
        hint = " (라인이나 다른 프로그램이 포트를 쓰고 있으면 끈다)" if any(w in str(exc).lower() for w in ("busy", "lock")) else ""
        print("포트를 열지 못했다: %s%s" % (exc, hint), file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
