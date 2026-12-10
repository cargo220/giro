#!/usr/bin/env python3
# 물건 찾기 스크립트가 지금 무엇을 잡는지 확인한다. 같은 설정으로 몇 장 찍어 덩어리와 모양 값을 보이고,
# 마지막 장에 덩어리 테두리와 찾는 영역(노랑)을 그린 화면을 PNG로 남긴다.
#   --detect obj    camera-obj.py(밝기로 찾기). 테두리 분홍 = 가장 큰 것, 초록 = 나머지
#   --detect color  camera-color.py(색으로 찾기). 테두리는 그 색, 덩어리마다 색 이름과 a·b·L 값을 보인다
# 카메라만 쓰고 팔·벨트는 건드리지 않는다. 셀(cell.sh)·라인·보정 도구·OpenMV IDE를 닫고 쓴다(포트 하나).
# 노출·게인은 config/camera.json의 그 카메라 값을 넣는다(camera_params.py). 밝기 조절(AUTO_GAIN)은 돌리지 않는다.
#
#   python3 camera_snap.py                       # cam1, 10장, captures/snap-<시각>.png
#   python3 camera_snap.py --label 3_under_L     # 파일 이름에 부품 이름을 붙인다
#   python3 camera_snap.py --camera cam2 --frames 20
#   python3 camera_snap.py --detect color --label yellow   # 색으로 찾기. 부품 색 실측에 쓴다
#   python3 camera_snap.py --detect color --set GAIN_DB=22 --label yellow-g22   # 이번만 값을 바꿔 찍는다
#   python3 camera_snap.py --camera cam2 --grid --label cam2-empty   # 카메라 좌표 격자를 그려 찾는 영역을 정할 때
#   python3 camera_snap.py --camera cam2 --grid --set "OBJ_ROI=(60,40,200,160)"   # 정한 영역을 이번만 넣어 확인
#
# 종류마다 찍어 보며 볼 것(부품 구별 계획 1단계, docs/superpowers/plans/2026-12-10-parts-sort.md):
#   - 모든 장에서 덩어리가 하나인지(구멍·곡면 반사로 갈라지지 않는지)
#   - 테두리가 부품을 다 덮는지(밝기·색 기준을 넘는지), 찾는 영역 끝에 잘리지 않는지
#   - 모양 값이 장마다 얼마나 흔들리는지(아래 요약의 ±)
#   - (color) 색 이름이 맞는지, 덩어리 L 상위 사분위가 95 아래인지(넘으면 노랑이 잘려 색을 잃는다)

import argparse
import base64
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SCRIPTS = {"obj": ROOT / "camera-obj.py", "color": ROOT / "camera-color.py"}

TAIL_OBJ = '''
import ubinascii
blobs = []
for n in range(FRAMES):
    img = sensor.snapshot()
    belt = img.get_histogram(roi=OBJ_ROI).get_percentile(BELT_PERCENTILE).l_value()
    level = max(L_MIN, belt + L_MARGIN)
    blobs = []
    if level < 100:
        blobs = img.find_blobs([(level, 100, -128, 127, -128, 127)], roi=OBJ_ROI, pixels_threshold=MIN_PIXELS,
                               area_threshold=MIN_PIXELS, merge=True, margin=MERGE_MARGIN)
    blobs = sorted(blobs, key=lambda b: -b.pixels())
    print("SNAP %d %d %d %s" % (n, belt, level, " ".join("OBJ@%d,%d;%s" % (b.cx(), b.cy(), shape(b)) for b in blobs)))
for i, b in enumerate(blobs):
    color = (255, 0, 255) if i == 0 else (0, 255, 0)
    img.draw_rectangle(b.rect(), color=color)
    img.draw_cross(b.cx(), b.cy(), color=color, size=6)
img.draw_rectangle(OBJ_ROI, color=(255, 255, 0))
img.compress(quality=92)
data = ubinascii.b2a_base64(img.bytearray()).strip()
for i in range(0, len(data), 1500):
    print("IMG " + data[i:i + 1500].decode())
print("IMGEND")
'''

# 색으로 찾기: SNAP 줄은 "SNAP 장 벨트a 벨트b 영역98%L 물건…", 덩어리마다 "SNAPC 장 이름 a b L가운데 L상위사분위".
TAIL_COLOR = '''
import ubinascii
blobs, names = [], []
for n in range(FRAMES):
    img = sensor.snapshot()
    top = img.get_histogram(roi=OBJ_ROI).get_percentile(ROI_CLIP_P).l_value()
    blobs = img.find_blobs(thresholds, roi=OBJ_ROI, pixels_threshold=MIN_PIXELS, area_threshold=MIN_PIXELS,
                           merge=True, margin=MERGE_MARGIN)
    blobs = sorted(blobs, key=lambda b: -b.pixels())
    names, found = [], []
    for b in blobs:
        bs = img.get_statistics(roi=b.rect(), thresholds=thresholds)
        name = name_of(b.code(), bs.a_mean(), bs.b_mean(), cast_a, cast_b)
        names.append(name)
        found.append("%s@%d,%d;%s" % (name, b.cx(), b.cy(), shape(b)))
        print("SNAPC %d %s %d %d %d %d" % (n, name, bs.a_mean(), bs.b_mean(), bs.l_median(), bs.l_uq()))
    print("SNAP %d %d %d %d %s" % (n, round(cast_a), round(cast_b), top, " ".join(found)))
for b, name in zip(blobs, names):
    color = DRAW.get(name, (255, 0, 255))
    img.draw_rectangle(b.rect(), color=color)
    img.draw_cross(b.cx(), b.cy(), color=color, size=6)
    img.draw_string(b.x(), max(b.y() - 10, 0), name, color=color)
img.draw_rectangle(OBJ_ROI, color=(255, 255, 0))
img.compress(quality=92)
data = ubinascii.b2a_base64(img.bytearray()).strip()
for i in range(0, len(data), 1500):
    print("IMG " + data[i:i + 1500].decode())
print("IMGEND")
'''

TAILS = {"obj": TAIL_OBJ, "color": TAIL_COLOR}


def draw_grid(img, scale=2, step=20, label_every=40):
    """카메라 좌표(화면을 scale배로 키우기 전 픽셀)로 step마다 격자선을, label_every마다 숫자를 그린다.
    찾는 영역(OBJ_ROI = x, y, 너비, 높이)을 화면에서 읽어 정할 때 쓴다."""
    import cv2
    h, w = img.shape[:2]
    for x in range(0, w // scale, step):
        major = x % label_every == 0
        cv2.line(img, (x * scale, 0), (x * scale, h - 1), (170, 170, 170) if major else (90, 90, 90), 1)
        if major:
            cv2.putText(img, str(x), (x * scale + 2, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 255), 1)
    for y in range(0, h // scale, step):
        major = y % label_every == 0
        cv2.line(img, (0, y * scale), (w - 1, y * scale), (170, 170, 170) if major else (90, 90, 90), 1)
        if major and y:
            cv2.putText(img, str(y), (2, y * scale - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 255), 1)
    return img


def parse_sets(items):
    """--set 이름=값 목록을 {이름: 값}으로. 값은 파이썬 글로 읽는다(22.0, True, (95, 152, 182, 83))."""
    import ast
    import re
    out = {}
    for item in items or []:
        name, sep, text = item.partition("=")
        name = name.strip()
        if not sep or not re.fullmatch(r"[A-Z][A-Z0-9_]*", name):
            raise ValueError("--set은 이름=값 꼴이다(이름은 스크립트 상수): %r" % item)
        try:
            out[name] = ast.literal_eval(text.strip())
        except (ValueError, SyntaxError):
            raise ValueError("--set 값을 읽지 못했다: %r" % item)
    return out


def script_values(camera=None, detect="obj", sets=None):
    """올릴 때 넣을 값. config/camera.json의 그 카메라 값 위에 sets(--set)를 덮는다.
    EXPOSURE_PERIODS는 config와 같이 형광등 주기 몇 개로 받아 EXPOSURE_US로 바꾼다."""
    import camera_params
    cfg = camera_params.load()
    vals, notes = camera_params.values(camera, SCRIPTS[detect].name, cfg)
    for name, value in (sets or {}).items():
        if name == "EXPOSURE_PERIODS":
            if not isinstance(value, int) or value < 1:
                raise ValueError("EXPOSURE_PERIODS는 1 이상의 정수다: %r" % (value,))
            vals["EXPOSURE_US"] = int(round(value * camera_params.flicker_period_us(cfg.get("mains_hz", 60))))
        else:
            vals[name] = value
    return vals, notes


def board_script(frames, camera=None, detect="obj", sets=None):
    """찾기 스크립트(detect: obj·color)의 설정 부분(while True 앞)을 그대로 쓰고, 몇 장 찍어 보내는 끝부분을 붙인다.
    camera를 주면 config/camera.json의 그 카메라 값(노출 주기·게인)을 넣고, sets(--set)로 더 바꾼다.
    밝기 조절(AUTO_GAIN)은 돌리지 않는다."""
    import camera_params
    path = SCRIPTS[detect]
    vals, _ = script_values(camera, detect, sets)
    src = camera_params.apply(path.read_text(encoding="utf-8"), vals)
    head = src[:src.index("while True:")]
    return head + "FRAMES = %d\n" % frames + TAILS[detect]


def main():
    ap = argparse.ArgumentParser(description="물건 찾기가 잡는 덩어리와 모양 값을 확인한다")
    ap.add_argument("--camera", default="cam1", help="config/devices.json의 카메라 이름")
    ap.add_argument("--detect", choices=sorted(SCRIPTS), default="obj",
                    help="obj = camera-obj.py(밝기로 찾기), color = camera-color.py(색으로 찾기)")
    ap.add_argument("--frames", type=int, default=10, help="찍을 장 수")
    ap.add_argument("--label", default="", help="파일 이름에 붙일 부품 이름")
    ap.add_argument("--set", action="append", default=[], metavar="이름=값",
                    help="이번만 바꿀 스크립트 상수(여러 번). 예: --set GAIN_DB=22 --set CHROMA_GAP=15")
    ap.add_argument("--out", default="", help="저장할 PNG 경로. 비우면 captures/snap-<시각>[-이름].png")
    ap.add_argument("--grid", action="store_true", help="카메라 좌표 격자(20 px마다, 숫자는 40 px마다)를 그린다")
    args = ap.parse_args()
    if not 1 <= args.frames <= 100:
        print("--frames는 1~100이다")
        return 1
    try:
        sets = parse_sets(args.set)
        vals, notes = script_values(args.camera, args.detect, sets)
        import camera_params
        camera_params.apply(SCRIPTS[args.detect].read_text(encoding="utf-8"), vals)   # 없는 이름이면 여기서 멈춘다
    except ValueError as exc:
        print(exc)
        return 1
    # 모양 값은 노출·게인·기준·영역에 따라 달라진다. 부품 지문(arm_cmd.py learn)과 견줄 때 같은 값인지 본다.
    print("%s(%s)에 넣는 값: %s" % (SCRIPTS[args.detect].name, args.camera, ", ".join(
        "%s=%s" % (k, camera_params.literal(v)) for k, v in vals.items()) or "-"))
    for n in notes:
        print("  " + n)

    import cv2
    import numpy as np
    from board_script import strip_comments
    from camera_link import REBOOT_WAIT, find_camera_port, open_camera
    import part_shapes

    class Log:
        info = staticmethod(print)
    try:
        cam, _ = open_camera(find_camera_port(args.camera), "auto", Log)
    except Exception as exc:
        hint = " (셀·라인·보정 도구·OpenMV IDE가 카메라를 쓰고 있으면 닫는다)" if any(
            w in str(exc).lower() for w in ("busy", "lock")) else ""
        print("카메라를 열지 못했다: %s%s" % (exc, hint))
        return 1
    rows, colors, chunks, done = [], [], [], False
    try:
        cam.stop()
        end = time.time() + REBOOT_WAIT
        while time.time() < end:
            cam.read_stdout()
            time.sleep(0.05)
        cam.exec(strip_comments(board_script(args.frames, args.camera, args.detect, sets)))
        cam.streaming(False)
        buf, t0 = "", time.time()
        while time.time() - t0 < 30 + args.frames and not done:
            buf += cam.read_stdout() or ""
            *lines, buf = buf.split("\n")
            for line in lines:
                line = line.strip()
                if line.startswith("SNAP ") and args.detect == "color":
                    _, n, ca, cb, top, *rest = line.split(" ")
                    rows.append((int(n), "벨트 색 a%d b%d 영역98%% L%d" % (int(ca), int(cb), int(top)),
                                 part_shapes.parse(" ".join(rest))))
                elif line.startswith("SNAP "):
                    _, n, belt, level, *rest = line.split(" ")
                    rows.append((int(n), "벨트 L%d 기준 L%d" % (int(belt), int(level)), part_shapes.parse(" ".join(rest))))
                elif line.startswith("SNAPC "):
                    _, n, name, a, b, lmed, luq = line.split(" ")
                    colors.append((int(n), name, int(a), int(b), int(lmed), int(luq)))
                elif line.startswith("IMG "):
                    chunks.append(line[4:])
                elif line == "IMGEND":
                    done = True
                elif line and ("Error" in line or "Traceback" in line or line.startswith(("물건", "색 찾기"))):
                    print("카메라: %s" % line)
            time.sleep(0.03)
    finally:
        try:
            cam.stop()
        finally:
            cam.disconnect()

    for n, head, objs in rows:
        print("%2d  %s  덩어리 %d개  %s" % (n, head, len(objs), "  ".join(
            "%s(%d,%d) px %d" % ("" if o["name"] == "OBJ" else o["name"] + " ", o["u"], o["v"], o["shape"].get("px", 0))
            for o in objs)))
    if colors:
        print("덩어리 색(이름: a·b 평균, L 가운데·상위 사분위의 가운데값과 장 수):")
        for name in sorted({c[1] for c in colors}):
            mine = [c for c in colors if c[1] == name]
            mid = [sorted(c[k] for c in mine)[len(mine) // 2] for k in (2, 3, 4, 5)]
            print("  %-6s a %4d  b %4d  L %3d/%3d  (%d개)%s" % (name, mid[0], mid[1], mid[2], mid[3], len(mine),
                  "  ← 밝은 쪽이 잘린다(게인을 내린다)" if mid[3] >= 95 else ""))
    counts = [len(objs) for _, _, objs in rows]
    if rows:
        print("덩어리 수: %s" % {c: counts.count(c) for c in sorted(set(counts))})
        big = [objs[0]["shape"] for _, _, objs in rows if objs]
        if big:
            print("가장 큰 덩어리 모양 값(가운데값 ± 흔들림):")
            for k, (med, sd) in part_shapes.summarize(big).items():
                print("  %-5s %8.2f ± %.2f" % (k, med, sd))
    else:
        print("카메라에서 SNAP 줄을 받지 못했다")
    if not chunks:
        print("화면을 받지 못했다")
        return 1
    jpg = base64.b64decode("".join(chunks))
    img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
    img = cv2.resize(img, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
    if args.grid:
        draw_grid(img)
    out = Path(args.out) if args.out else ROOT / "captures" / ("snap-%s%s.png" % (
        time.strftime("%Y%m%d-%H%M%S"), "-" + args.label if args.label else ""))
    out.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out), img)
    print("화면 저장: %s" % out)
    return 0 if counts and all(c == 1 for c in counts) else 2


if __name__ == "__main__":
    sys.exit(main())
