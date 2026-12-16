#!/usr/bin/env python3
# 롤러 위 원기둥 검사 사진을 벨트 위치와 함께 모은다(ROS 노드). 셀(cell.sh)과 같이 띄운다.
#
#   source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=27
#   python3 inspect_record.py                  # line1, 벨트 2 mm마다 한 장
#   python3 inspect_record.py --step-mm 1.0    # 더 촘촘히
#
# 라인(line_controller_node.py roller_inspect)이 롤러 검사 중(line/inspect의 active이고 done이 아님)이고 팔이 일하지
# 않을 때(line/arm_busy False)만 찍는다. 팔이 롤러 위에 있으면 위 조명을 가리기 때문이다(2026-12-10 Lee).
# 벨트는 돌면서 찍는다. 노출 8.3 ms에 12 mm/s면 한 장 찍는 동안 0.1 mm 움직인다.
#
# 원기둥 하나마다 dataset/inspect/<시각>/에 frame-0001.png …와 meta.jsonl을 남긴다. meta 한 줄은
#   {"file", "time", "d"(벨트 위치 mm), "angle_deg"(롤러에 올린 뒤 처음 찍은 장에서 돈 각도, 0~360), "range_mm"}
# 각도 = (d − 첫 장의 d) ÷ rev_mm × 360. 뒤로 돌면 각도가 줄어든다(같은 각도를 다시 찍은 장도 남는다).
# 사진은 카메라 노드(block_bridge_node.py)가 보내는 화면(camera/image_raw) 그대로라 해상도가 그 화면과 같다.
# 판정(정상·불량)은 이 사진으로 한다(cylinder_judge.py, arm_cmd.py sort loop가 검사가 끝나면 부른다).
#
# 사진 상태: 찍은 장의 각도로 원기둥 둘레를 얼마나 봤는지 센다. 1초마다와 한 장 찍을 때마다 line/inspect_photos(JSON)로
#   {"run"(라인의 검사 번호), "dir"(폴더), "frames", "max_gap_deg"(둘레에서 가장 크게 빈 각도), "complete", "open"}
# 을 낸다. complete는 MIN_FRAMES장 넘게 찍었고 빈 각도가 max_gap_deg 이하일 때다. 라인(photo_check)은 벨트 거리만이 아니라
# 이 complete까지 봐야 한 바퀴를 다 봤다고 한다. 벨트 거리만 세면 카메라가 1초 멈춘 동안(약 38°) 사진 없이 지나간 각도도
# 본 것으로 쳤다(2026-12-15 Fable 검토). 팔이 가려 안 찍은 장도 빈 각도로 남는다.
# 라인이 검사 번호(run)를 바꾸면(다음 원기둥, 판정이 모름이라 한 바퀴 더) 새 폴더에 찍는다. 검사가 끝나도 마지막 폴더의
# 상태는 다음 검사가 시작될 때까지 계속 낸다(sort loop가 그 폴더를 판정한다).

import argparse
import json
import re
import shutil
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "dataset" / "inspect"
MIN_FRAMES = 8          # cylinder_judge.MIN_FRAMES와 같다
MAX_GAP_DEG = 20.0      # cylinder_judge.MAX_GAP_DEG와 같다
RUN_NAME = re.compile(r"^\d{8}-\d{6}(-\d+)?$")     # 이 도구가 만든 폴더 이름(<시각>, 같은 초면 <시각>-2)


def prune(out_dir, keep):
    """out_dir에서 이 도구가 만든 폴더(RUN_NAME)를 이름(시각) 순으로 가장 최근 keep개만 남기고 지운다. 지운 폴더 목록.
    line2 판정용 사진(state/panel_live)이 쌓이지 않게 한다(2026-12-16 Lee: 사진은 모으지 않고 판정만)."""
    runs = sorted(p for p in Path(out_dir).iterdir() if p.is_dir() and RUN_NAME.match(p.name))
    gone = runs[:max(len(runs) - keep, 0)]
    for p in gone:
        shutil.rmtree(p, ignore_errors=True)
    return gone


def max_gap(angles):
    """각도(0~360)들을 둘레에 늘어놓았을 때 가장 크게 빈 각도. 두 장 아래면 360."""
    if len(angles) < 2:
        return 360.0
    a = sorted(float(x) % 360.0 for x in angles)
    return max([a[i + 1] - a[i] for i in range(len(a) - 1)] + [a[0] + 360.0 - a[-1]])


class InspectRecorder:
    """한 장마다 찍을지 정하고, 원기둥(검사 한 번)마다 폴더를 나눈다. 파일 쓰기는 save(path, image)로 넘겨받는다."""

    def __init__(self, out_dir, save, rev_mm=113.1, step_mm=2.0, max_gap_deg=MAX_GAP_DEG, clock=time.time, keep=None):
        self.out_dir = Path(out_dir)
        self.keep = keep                # 있으면 새 폴더를 만들 때 가장 최근 keep개만 남긴다(prune)
        self.save = save
        self.rev_mm = rev_mm
        self.step_mm = step_mm
        self.max_gap_deg = max_gap_deg
        self.clock = clock
        self.run_dir = None
        self.run = None                 # 라인의 검사 번호(line/inspect의 run)
        self.last_dir = None            # 마지막으로 찍은 폴더(검사가 끝나도 남긴다)
        self.angles = []
        self.d0 = None
        self.last_d = None
        self.count = 0

    def on_frame(self, image, d, insp, arm_busy):
        """화면 한 장. 찍었으면 meta 사전, 아니면 None."""
        active = bool(insp and insp.get("active") and not insp.get("done"))
        if not active:
            self.run_dir = None         # 검사가 끝나거나 롤러가 비면 다음 원기둥은 새 폴더
            return None
        run = insp.get("run")
        if self.run_dir is not None and run != self.run:
            self.run_dir = None         # 라인이 검사를 새로 시작했다(다음 원기둥, 한 바퀴 더)
        if arm_busy or d is None or image is None:
            return None
        if self.run_dir is None:
            stamp = time.strftime("%Y%m%d-%H%M%S", time.localtime(self.clock()))
            self.run_dir = self.out_dir / stamp
            k = 1
            while self.run_dir.exists():                    # 같은 초에 다시 시작해도 폴더를 섞지 않는다
                k += 1
                self.run_dir = self.out_dir / ("%s-%d" % (stamp, k))
            self.run_dir.mkdir(parents=True)
            if self.keep:
                prune(self.out_dir, self.keep)
            self.run, self.last_dir, self.angles = run, self.run_dir, []
            self.d0, self.last_d, self.count = d, None, 0
        if self.last_d is not None and abs(d - self.last_d) < self.step_mm:
            return None
        self.count += 1
        name = "frame-%04d.png" % self.count
        self.save(self.run_dir / name, image)
        meta = {"file": name, "time": round(self.clock(), 3), "d": round(d, 2),
                "angle_deg": round(((d - self.d0) / self.rev_mm * 360.0) % 360.0, 1),
                "range_mm": insp.get("range_mm")}
        if insp.get("kind") == "sweep":
            # line2 앞뒤 촬영: 각도는 뜻이 없고, 처음 자리에서 벨트가 간 거리(d − d0)와 구간(leg 0~2)이 쓸모 있다
            meta.update({"kind": "sweep", "leg": insp.get("leg"), "offset_mm": round(d - self.d0, 2)})
        with open(self.run_dir / "meta.jsonl", "a", encoding="utf-8") as f:
            f.write(json.dumps(meta, ensure_ascii=False) + "\n")
        self.last_d = d
        self.angles.append(meta["angle_deg"])
        return meta

    def status(self):
        """line/inspect_photos로 낼 마지막 폴더의 사진 상태. 아직 찍은 적이 없으면 run·dir이 None."""
        gap = max_gap(self.angles)
        return {"run": self.run, "dir": None if self.last_dir is None else str(self.last_dir),
                "frames": len(self.angles), "max_gap_deg": round(gap, 1),
                "complete": len(self.angles) >= MIN_FRAMES and gap <= self.max_gap_deg,
                "open": self.run_dir is not None}


def main(argv=None):
    ap = argparse.ArgumentParser(description="롤러 검사 사진을 벨트 위치와 함께 모은다")
    ap.add_argument("--line", default="line1", help="라인 이름(config/devices.json)")
    ap.add_argument("--step-mm", type=float, default=2.0, help="벨트가 이만큼 움직일 때마다 한 장(2 mm ≈ 6.4°)")
    ap.add_argument("--rev-mm", type=float, default=113.1, help="원기둥 한 바퀴에 드는 벨트 거리")
    ap.add_argument("--max-gap-deg", type=float, default=MAX_GAP_DEG,
                    help="둘레에서 이보다 크게 빈 각도가 없어야 다 찍은 것(complete)")
    ap.add_argument("--out", default=str(OUT), help="저장 폴더")
    ap.add_argument("--keep", type=int, default=None, help="있으면 가장 최근 이만큼의 폴더만 남긴다(판정용, 사진을 모으지 않음)")
    args = ap.parse_args(argv)

    import cv2
    import numpy as np
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    from std_msgs.msg import Bool, Float32, String
    import devices

    ns = (devices.line(args.line).get("namespace") or "").strip("/")
    topic = (lambda t: "/%s/%s" % (ns, t)) if ns else (lambda t: "/" + t)

    def save(path, img):
        cv2.imwrite(str(path), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))

    rec = InspectRecorder(args.out, save, rev_mm=args.rev_mm, step_mm=args.step_mm, max_gap_deg=args.max_gap_deg,
                          keep=args.keep)
    latest = {"d": None, "insp": None, "busy": False}
    rclpy.init()
    node = Node("inspect_record")
    photos_pub = node.create_publisher(String, topic("line/inspect_photos"), 10)

    def publish_status():
        photos_pub.publish(String(data=json.dumps(rec.status(), ensure_ascii=False)))

    def on_image(msg):
        if msg.encoding != "rgb8":
            return
        img = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.width, 3)
        meta = rec.on_frame(img, latest["d"], latest["insp"], latest["busy"])
        if meta:
            print("%s  d %.1f mm  %.0f°" % (meta["file"], meta["d"], meta["angle_deg"]), flush=True)
            publish_status()

    node.create_subscription(Image, topic("camera/image_raw"), on_image, 1)
    node.create_timer(1.0, publish_status)
    node.create_subscription(Float32, topic("conveyor/position"), lambda m: latest.__setitem__("d", m.data), 10)
    node.create_subscription(String, topic("line/inspect"), lambda m: latest.__setitem__("insp", json.loads(m.data)), 10)
    node.create_subscription(Bool, topic("line/arm_busy"), lambda m: latest.__setitem__("busy", m.data), 10)
    print("검사 사진 모으기: %s, 벨트 %.1f mm마다, %s에 저장%s. Ctrl+C로 끝낸다" % (
        args.line, args.step_mm, args.out, "(가장 최근 %d개 폴더만 남김)" % args.keep if args.keep else ""))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
