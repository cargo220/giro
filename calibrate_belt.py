#!/usr/bin/env python3
# 벨트 방향이 화면의 어느 축인지, D 1 mm에 몇 px 움직이는지 재서 그 라인의 보정 파일에 쓴다.
# 라인은 config/devices.json의 lines 이름이다. line1이면 config/line.yaml, line2면 config/line2.yaml이다.
#
# 준비: 셀을 띄워 둔다(벨트 노드와 block_bridge_node가 떠 있어야 한다). 자동(a)은 끈다.
#       벨트 위 찾는 영역 가운데쯤에 부품을 하나만 둔다. 팔은 화면 밖에 둔다.
#   python3 calibrate_belt.py
#   python3 calibrate_belt.py --mm 30 --dry-run
#   python3 calibrate_belt.py --line line2 --center   # 그 라인 토픽을 보고, 세울 자리도 찾는 영역 가운데로 쓴다
#
# 부품을 공급(camera_direction) 반대쪽으로 --mm만큼 옮겨 재고 되돌린다. 세울 자리 너머로 밀려나지 않게 한다.
# 세울 자리(center_x·center_y)는 --center일 때만 쓴다. 그 라인 카메라가 셀에서 돌리는 찾기 스크립트(--detect)의
# 찾는 영역(config/camera.json, 없으면 스크립트 기본값) 가운데다. 집는 자세에 맞춰 잰 자리(line1의 164, 181)를
# 덮지 않게 기본은 알리기만 한다. 2026-12-15 line2가 재지 않은 값(+1.0 px/mm, 옛 camera-ros.py 영역 가운데 189, 134)으로
# 돌아, 들어오는 부품을 세울 자리를 지나친 것으로 보고 벨트를 거꾸로 121 mm 돌렸다.

import argparse
import re
import sys
import time
from pathlib import Path

import rclpy
import yaml
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String

import camera_params
import devices

ROOT = Path(__file__).resolve().parent
BLOCK_RE = re.compile(r"([A-Z]+)@(-?\d+),(-?\d+)")
ROI_RE = re.compile(r"^(?:OBJ_ROI|SEARCH_ROI)\s*=\s*\((\d+),\s*(\d+),\s*(\d+),\s*(\d+)\)", re.M)
# 셀의 detect 인자 → 보드 찾기 스크립트(launch/line_parts.py의 CAMERA_SCRIPTS와 같다)
CAMERA_SCRIPTS = {"block": "camera-ros.py", "obj": "camera-obj.py", "color": "camera-color.py"}


def camera_roi(camera, detect, cfg=None, root=ROOT):
    """그 카메라에서 셀이 돌리는 찾기 스크립트의 찾는 영역 (x, y, w, h). config/camera.json 값이 먼저, 없으면 스크립트 기본값."""
    script = CAMERA_SCRIPTS[detect]
    vals, _ = camera_params.values(camera, script, cfg)
    for key in ("OBJ_ROI", "SEARCH_ROI"):
        if vals.get(key):
            return tuple(int(v) for v in vals[key])
    m = ROI_RE.search((root / script).read_text(encoding="utf-8"))
    return tuple(map(int, m.groups())) if m else None


def roi_center(roi):
    x, y, w, h = roi
    return x + w / 2.0, y + h / 2.0


def away_mm(mm, camera_direction):
    """잴 때 옮기는 D: 공급(camera_direction) 반대쪽으로 |mm|."""
    return -abs(float(mm)) if camera_direction > 0 else abs(float(mm))


class Calibrator(Node):
    def __init__(self, namespace=""):
        super().__init__("calibrate_belt", namespace="/" + namespace if namespace else None)
        self.blocks = []
        self.position = None
        self.moving = True
        self.create_subscription(String, "blocks", self.on_blocks, 10)
        self.create_subscription(Float32, "conveyor/position", self.on_position, 10)
        self.create_subscription(Bool, "conveyor/moving", self.on_moving, 10)
        self.move_pub = self.create_publisher(Float32, "conveyor/move", 10)

    def on_blocks(self, msg):
        self.blocks.append((time.time(), BLOCK_RE.findall(msg.data)))

    def on_position(self, msg):
        self.position = msg.data

    def on_moving(self, msg):
        self.moving = msg.data

    def spin_for(self, sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_still(self, timeout=15.0):
        end = time.time() + timeout
        while time.time() < end:
            self.spin_for(0.1)
            if not self.moving and self.position is not None:
                self.spin_for(0.5)
                if not self.moving:
                    return True
        return False

    def measure(self, sec=1.5):
        # 블럭이 정확히 하나 보인 프레임만 평균한다.
        start = time.time()
        self.spin_for(sec)
        xs, ys = [], []
        for t, found in self.blocks:
            if t >= start and len(found) == 1:
                xs.append(float(found[0][1]))
                ys.append(float(found[0][2]))
        if len(xs) < 5:
            return None
        xs.sort()
        ys.sort()
        return xs[len(xs) // 2], ys[len(ys) // 2], len(xs)

    def move(self, mm):
        self.move_pub.publish(Float32(data=float(mm)))
        self.spin_for(0.3)
        return self.wait_still()


def main():
    parser = argparse.ArgumentParser(description="벨트 방향·축척 측정")
    parser.add_argument("--mm", type=float, default=30.0, help="잴 때 옮기는 거리(공급 반대쪽)")
    parser.add_argument("--dry-run", action="store_true", help="결과만 보이고 파일은 쓰지 않는다")
    parser.add_argument("--line", default="line1", help="config/devices.json의 라인 이름")
    parser.add_argument("--detect", default="color", choices=sorted(CAMERA_SCRIPTS),
                        help="셀을 띄운 detect 값(찾는 영역을 고를 스크립트)")
    parser.add_argument("--center", action="store_true", help="세울 자리도 찾는 영역 가운데로 쓴다")
    args = parser.parse_args()
    try:
        line = devices.line(args.line)
    except devices.DeviceError as exc:
        sys.exit(str(exc))
    config = ROOT / line["params"]
    data = yaml.safe_load(config.read_text(encoding="utf-8"))
    params = data["line_controller"]["ros__parameters"]
    camera_dir = -1 if int(params.get("camera_direction", -1)) < 0 else 1

    rclpy.init()
    node = Calibrator(line.get("namespace", ""))
    try:
        if not node.wait_still():
            sys.exit("벨트 위치를 받지 못했다. launch의 conveyor_node가 떠 있는지 본다")
        first = node.measure()
        if first is None:
            sys.exit("블럭 하나가 안정적으로 보이지 않는다. 측정 범위 안에 블럭을 하나만 둔다")
        d0 = node.position
        print("처음  D %.2f mm  블럭 (%.1f, %.1f)  %d프레임" % (d0, *first))
        # 공급 반대쪽으로 옮긴다. 세울 자리 너머로 밀려나지 않는다.
        if not node.move(away_mm(args.mm, camera_dir)):
            sys.exit("벨트가 멈추지 않았다")
        second = node.measure()
        d1 = node.position
        node.move(d0 - d1)
        if second is None:
            sys.exit("옮긴 뒤 블럭을 놓쳤다. --mm을 줄여 다시 한다")
        print("옮김  D %.2f mm  블럭 (%.1f, %.1f)  %d프레임" % (d1, *second))
        dd = d1 - d0
        dx, dy = second[0] - first[0], second[1] - first[1]
        axis = "x" if abs(dx) >= abs(dy) else "y"
        px_per_mm = (dx if axis == "x" else dy) / dd
        cross = abs(dy if axis == "x" else dx)
        print("결과  축 %s, %.3f px/mm (D %+.1f mm에 %+.1f px, 다른 축 %.1f px)"
              % (axis, px_per_mm, dd, dx if axis == "x" else dy, cross))
        if cross > 0.3 * max(abs(dx), abs(dy)):
            print("경고: 벨트가 화면 축과 꽤 비스듬하다. 카메라 방향을 확인한다")

        params["axis"] = axis
        params["px_per_mm"] = round(px_per_mm, 4)
        travel = 1 if px_per_mm * camera_dir > 0 else -1
        print("공급(D%s)하면 부품은 화면 %s가 %s 쪽으로 간다" % ("+" if camera_dir > 0 else "-", axis,
                                                       "커지는" if travel > 0 else "작아지는"))
        keys = ["axis", "px_per_mm"]
        roi = camera_roi(line["camera"], args.detect)
        if roi:
            cx, cy = roi_center(roi)
            if args.center:
                params["center_x"], params["center_y"] = cx, cy
                keys += ["center_x", "center_y"]
                print("세울 자리  %s 찾는 영역 %s 가운데 → (%.0f, %.0f)" % (line["camera"], roi, cx, cy))
            else:
                print("세울 자리는 그대로 (%s, %s). 찾는 영역 %s 가운데는 (%.0f, %.0f)이고, 쓰려면 --center"
                      % (params.get("center_x"), params.get("center_y"), roi, cx, cy))
        if args.dry_run:
            print("--dry-run이라 파일은 그대로 둔다")
            return 0
        text = config.read_text(encoding="utf-8")
        # 주석을 남기려고 값만 바꾼다.
        for key in keys:
            # axis는 따옴표로 쓴다. YAML은 맨 y를 참(yes)으로 읽는다.
            value = '"%s"' % params[key] if key == "axis" else str(params[key])
            text = re.sub(r"(^\s*%s:\s*)([^\s#]+)" % key, lambda m: m.group(1) + value,
                          text, count=1, flags=re.M)
        config.write_text(text, encoding="utf-8")
        print("%s에 썼다" % config)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
