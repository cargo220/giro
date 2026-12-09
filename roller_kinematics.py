#!/usr/bin/env python3
# 머플러 롤러 스테이션의 기구학이다. 벨트를 거리(mm)로만 움직이고, 그때 롤러와 원기둥이 몇 도 도는지 계산한다.
# 롤러를 각도로 돌리는 명령은 두지 않는다. 벨트는 지금처럼 conveyor/move(mm)나 키보드로 옮긴다.
#
#   python3 roller_kinematics.py geom            # 얹힘 높이, 접촉 각도, 벨트 틈, 1°·한 바퀴에 드는 벨트 거리
#   python3 roller_kinematics.py belt 9.4        # 벨트 9.4 mm에 롤러·원기둥이 도는 각도
#   python3 roller_kinematics.py deg 30          # 원기둥 30°에 드는 벨트 거리(계획용)
#   python3 roller_kinematics.py watch           # 셀이 떠 있을 때 벨트 위치를 받아 지금까지 돈 각도를 보인다
#
# 모양(옆에서 본 단면)
#   롤러 두 개(반지름 r)가 축 간격 s로 나란히 있고, 원기둥(반지름 R)이 그 사이에 얹힌다.
#   롤러 아랫면이 벨트 윗면에 닿아, 벨트가 움직이면 롤러가 돌고 롤러가 원기둥을 돌린다.
#   얹힌 원기둥 중심 높이(롤러 축 기준)  h = sqrt((R + r)^2 - (s / 2)^2)
#   벨트와 원기둥 사이 틈                 h - R + r  (0 이하면 원기둥이 벨트에 닿는다)
# 회전(미끄럼 비율 slip)
#   롤러 각도    θr = d / r                    벨트 +D 방향으로 갈 때를 +로 둔다
#   원기둥 각도  θc = -(1 - slip) · d / R      롤러와 반대로 돈다. 롤러 반지름은 식에서 빠진다
#   그래서 미끄럼이 없으면 벨트 π·2R 에 원기둥이 한 바퀴 돈다(CAD 지름 36 mm면 113.1 mm).
#
# 치수는 config/roller.json에 둔다. 없으면 CAD 값(DEFAULTS)을 쓴다.

import argparse
import json
import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CONFIG = ROOT / "config" / "roller.json"
DEFAULTS = {
    "line": "line1",               # 롤러가 얹힌 벨트의 라인(config/devices.json)
    "roller_diameter_mm": 15.0,
    "cylinder_diameter_mm": 36.0,
    "axis_spacing_mm": 31.0,
    "slip": 0.0,
}
PRINT_SEC = 0.2


def load(path=None):
    path = Path(path) if path else CONFIG
    cfg = dict(DEFAULTS)
    if path.exists():
        with open(path, encoding="utf-8") as f:
            cfg.update(json.load(f))
    return cfg


@dataclass(frozen=True)
class Geometry:
    roller_diameter_mm: float
    cylinder_diameter_mm: float
    axis_spacing_mm: float
    slip: float = 0.0

    @classmethod
    def from_dict(cls, cfg):
        g = cls(float(cfg["roller_diameter_mm"]), float(cfg["cylinder_diameter_mm"]),
                float(cfg["axis_spacing_mm"]), float(cfg.get("slip", 0.0)))
        g.check()
        return g

    @property
    def r(self):
        return self.roller_diameter_mm / 2.0

    @property
    def R(self):
        return self.cylinder_diameter_mm / 2.0

    def check(self):
        for name in ("roller_diameter_mm", "cylinder_diameter_mm", "axis_spacing_mm"):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError("%s는 0보다 커야 한다: %r" % (name, value))
        if not 0.0 <= self.slip < 1.0:
            raise ValueError("slip은 0 이상 1 미만이다: %r" % self.slip)
        if self.axis_spacing_mm <= self.roller_diameter_mm:
            raise ValueError("축 간격 %.1f mm가 롤러 지름 %.1f mm 이하라 롤러끼리 닿는다"
                             % (self.axis_spacing_mm, self.roller_diameter_mm))
        if self.axis_spacing_mm / 2.0 >= self.R + self.r:
            raise ValueError("축 간격 %.1f mm가 너무 넓어 원기둥이 롤러 사이로 빠진다" % self.axis_spacing_mm)
        if self.belt_clearance_mm <= 0:
            raise ValueError("원기둥이 롤러 사이로 내려가 벨트에 닿는다(틈 %.1f mm)" % self.belt_clearance_mm)

    @property
    def center_height_mm(self):
        """롤러 축 높이에서 얹힌 원기둥 중심까지."""
        return math.sqrt((self.R + self.r) ** 2 - (self.axis_spacing_mm / 2.0) ** 2)

    @property
    def contact_angle_deg(self):
        """원기둥 중심에서 본 접촉점 방향이 수직에서 벌어진 각도."""
        return math.degrees(math.atan2(self.axis_spacing_mm / 2.0, self.center_height_mm))

    @property
    def belt_clearance_mm(self):
        """원기둥 아랫면과 벨트 윗면(롤러 아랫면 높이) 사이 틈."""
        return self.center_height_mm - self.R + self.r

    @property
    def mm_per_turn(self):
        """원기둥 한 바퀴에 드는 벨트 거리."""
        return 2.0 * math.pi * self.R / (1.0 - self.slip)

    @property
    def mm_per_degree(self):
        return self.mm_per_turn / 360.0


def motion(geom, belt_mm):
    """벨트가 belt_mm 움직였을 때 롤러·원기둥이 도는 각도(°). 부호는 머리 주석."""
    roller = math.degrees(belt_mm / geom.r)
    cylinder = -math.degrees((1.0 - geom.slip) * belt_mm / geom.R) + 0.0   # + 0.0은 -0.0을 0.0으로 바꾼다
    return {"belt_mm": belt_mm, "roller_deg": roller, "cylinder_deg": cylinder, "cylinder_turns": cylinder / 360.0}


def belt_for_cylinder(geom, cylinder_deg):
    """원기둥을 cylinder_deg 돌리려면 벨트를 얼마나(부호 포함) 옮겨야 하는지."""
    return -math.radians(cylinder_deg) * geom.R / (1.0 - geom.slip)


class Tracker:
    """벨트 D축 위치를 받아 처음 받은 위치부터 돈 각도를 센다."""

    def __init__(self, geom):
        self.geom = geom
        self.start = None
        self.position = None

    def update(self, position):
        if self.start is None:
            self.start = position
        self.position = position
        return motion(self.geom, position - self.start)

    def reset(self):
        self.start = self.position


def describe(m):
    return "벨트 %+.2f mm → 롤러 %+.1f°, 원기둥 %+.1f° (%+.3f 바퀴)" % (
        m["belt_mm"], m["roller_deg"], m["cylinder_deg"], m["cylinder_turns"])


def show_geometry(cfg, geom):
    print("롤러 지름 %.2f mm ×2, 축 간격 %.2f mm, 원기둥 지름 %.2f mm, 미끄럼 %.1f%%" % (
        geom.roller_diameter_mm, geom.axis_spacing_mm, geom.cylinder_diameter_mm, geom.slip * 100))
    print("얹힌 원기둥 중심 높이(롤러 축 기준) %.2f mm, 접촉 각도 %.1f°, 원기둥과 벨트 사이 틈 %.2f mm" % (
        geom.center_height_mm, geom.contact_angle_deg, geom.belt_clearance_mm))
    print("원기둥 한 바퀴 = 벨트 %.2f mm, 1° = %.3f mm" % (geom.mm_per_turn, geom.mm_per_degree))
    print("롤러가 얹힌 라인: %s (config/roller.json)" % cfg.get("line"))


def watch(cfg, geom, line_name):
    """셀이 떠 있을 때 그 라인의 conveyor/position을 받아 각도를 보이고 roller/... 토픽으로도 낸다."""
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from std_msgs.msg import Float32

    import devices

    namespace = devices.line(line_name).get("namespace", "")
    prefix = "/" + namespace if namespace else ""
    rclpy.init()
    node = rclpy.create_node("roller_watch")
    tracker = Tracker(geom)
    pubs = {key: node.create_publisher(Float32, "%s/roller/%s" % (prefix, key), 10)
            for key in ("belt_mm", "roller_deg", "cylinder_deg")}
    last = {"text": None, "at": 0.0}

    def on_position(msg):
        m = tracker.update(float(msg.data))
        for key, pub in pubs.items():
            pub.publish(Float32(data=float(m[key])))
        text = describe(m)
        if text != last["text"] and time.time() - last["at"] >= PRINT_SEC:
            print(text, flush=True)
            last.update(text=text, at=time.time())

    node.create_subscription(Float32, "%s/conveyor/position" % prefix, on_position, 10)
    print("%s 벨트 위치(%s/conveyor/position)를 기다린다. 처음 받은 위치를 0으로 센다. Ctrl+C로 끝" % (
        line_name, prefix), flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if tracker.position is not None:
            print("합계: " + describe(motion(geom, tracker.position - tracker.start)))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description="롤러 스테이션 기구학: 벨트 거리 → 롤러·원기둥 각도")
    ap.add_argument("--config", help="치수 파일. 없으면 config/roller.json")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("geom", help="얹힘 높이, 접촉 각도, 틈, 1°·한 바퀴에 드는 벨트 거리")
    p = sub.add_parser("belt", help="벨트 거리(mm)에 도는 각도")
    p.add_argument("mm", type=float, nargs="+")
    p = sub.add_parser("deg", help="원기둥 각도(°)에 드는 벨트 거리")
    p.add_argument("deg", type=float, nargs="+")
    p = sub.add_parser("watch", help="셀이 떠 있을 때 벨트 위치로 지금까지 돈 각도")
    p.add_argument("--line", help="라인 이름. 없으면 config/roller.json의 line")
    args = ap.parse_args(argv)
    cfg = load(args.config)
    try:
        geom = Geometry.from_dict(cfg)
    except (KeyError, ValueError) as exc:
        print("롤러 치수가 맞지 않는다: %s" % exc, file=sys.stderr)
        return 1
    if args.cmd == "geom":
        show_geometry(cfg, geom)
    elif args.cmd == "belt":
        for mm in args.mm:
            print(describe(motion(geom, mm)))
    elif args.cmd == "deg":
        for deg in args.deg:
            print("원기둥 %+.1f° ← 벨트 %+.2f mm" % (deg, belt_for_cylinder(geom, deg)))
    else:
        return watch(cfg, geom, args.line or cfg.get("line", "line1"))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
