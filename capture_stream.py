#!/usr/bin/env python3
# 종류 인식(1단계) 학습용 사진을 모은다. 카메라에 camera-color.py를 그림 없이(DRAW_FRAME False) 올리고,
# IDE로 가는 화면(JPEG를 푼 것)과 BLOCKS 줄을 같이 받아 일정 간격으로 저장한다.
# 라인에서 종류를 판단할 때도 같은 화면을 쓰므로, 학습과 사용의 화면이 같다. 노출·게인은 config/camera.json 값이다.
# 카메라만 쓰고 팔·벨트는 건드리지 않는다. 셀·라인·팔 도구·OpenMV IDE를 닫고 쓴다(포트 하나).
#
#   python3 capture_stream.py --part 4tank-blue --model 4_tank --color blue
#   python3 capture_stream.py --part NG-4tank-yellow --model 4_tank --color yellow --ng --seconds 40
#
# 찍는 동안 손으로 부품 자리를 3~4번 옮긴다(옮긴 뒤 1초 멈춤). 순서는 docs/2026-12-10-vision-photos.md.
#
# 저장: dataset/stream/<부품 ID>/<부품 ID>_<번호 6자리>.png 와 같은 이름의 .json
#   json: 부품 ID, 모델, 색, 정상/불량(state), 카메라, 번호, 시각, 화면 크기, 실제 노출·게인,
#         그때의 BLOCKS 줄과 읽은 물건 목록(objects, part_shapes.parse 형식. 줄을 아직 못 받았으면 null)
#   session-<시각>.json: 찍은 설정과 요약
# 상자 이름표는 현장 밖에서 PC가 색으로 자동으로 만든다(설계 docs/superpowers/specs/2026-12-10-part-vision-design.md).

import argparse
import json
import re
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SCRIPT = ROOT / "camera-color.py"
STREAM = ROOT / "dataset" / "stream"
PARTS = ROOT / "dataset" / "parts"

MODELS = ("M1", "M2", "M3", "1_upper", "2_middle_L", "2_middle_R", "3_under_L", "3_under_R",
          "4_tank", "5_rear", "6_fender")
COLORS = ("red", "blue", "green", "yellow")
PART_ID_RE = re.compile(r"^[A-Za-z0-9-]+$")
START_RE = re.compile(r"노출 (\d+) us, 게인 (-?[\d.]+) dB")
PREFIX = "BLOCKS"


def board_source(camera=None):
    """올릴 camera-color.py 글. 그 카메라 값(노출·게인)을 넣고 화면에는 그리지 않게 하고 주석을 뺀다."""
    import camera_params
    from board_script import strip_comments
    vals, _ = camera_params.values(camera, SCRIPT.name)
    vals = dict(vals, DRAW_FRAME=False)
    return strip_comments(camera_params.apply(SCRIPT.read_text(encoding="utf-8"), vals))


def problem(part_id, model, color):
    """입력이 틀렸으면 알릴 말, 맞으면 None."""
    if not PART_ID_RE.match(part_id):
        return "부품 ID는 영문·숫자·하이픈만 쓴다: %r" % part_id
    if model not in MODELS:
        return "모델은 %s 가운데 하나다: %r" % (", ".join(MODELS), model)
    if color not in COLORS:
        return "색은 %s 가운데 하나다: %r" % ("/".join(COLORS), color)
    return None


def part_type(model):
    """부품 기록의 type(flat/cowl/muffler). 머플러 M1~M3 말고는 카울 패널이다."""
    return "muffler" if model.startswith("M") else "cowl"


def update_part_record(path, part_id, model, color, ng):
    """dataset/parts/<부품 ID>.json에 모델·종류·색·불량 여부를 채운다. 광택처럼 이미 있는 칸은 두고,
    빈 칸은 capture_dataset.py가 처음 쓸 때 묻는다."""
    path = Path(path)
    rec = json.loads(path.read_text(encoding="utf-8")) if path.exists() else {
        "part_id": part_id, "type": None, "color": None, "finish": None, "made": "", "defects": [], "note": ""}
    rec["model"] = model
    rec["type"] = rec.get("type") or part_type(model)
    rec["color"] = rec.get("color") or color
    rec["ng"] = bool(ng)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(rec, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return rec


def next_index(folder):
    nums = [int(t) for p in Path(folder).glob("*.png") for t in p.stem.split("_") if len(t) == 6 and t.isdigit()]
    return max(nums, default=0) + 1


class Recorder:
    """보드 줄과 화면을 받아, every초마다 화면 한 장과 그때의 BLOCKS 줄을 저장한다."""

    def __init__(self, out_dir, meta, every):
        self.out = Path(out_dir)
        self.meta = dict(meta)
        self.every = every
        self.buf = ""
        self.line = None          # 마지막 BLOCKS 줄의 뒷부분. 아직 못 받았으면 None
        self.settings = {}
        self.last_save = None
        self.seq = None
        self.saved = 0
        self.one = 0

    def feed_text(self, text):
        """보드가 찍은 글을 받는다. BLOCKS가 아닌 줄(설정·오류)은 돌려준다."""
        messages = []
        self.buf += text or ""
        *lines, self.buf = self.buf.split("\n")
        for line in lines:
            line = line.strip()
            if not line:
                continue
            if line == PREFIX or line.startswith(PREFIX + " "):
                self.line = line[len(PREFIX):].strip()
                continue
            m = START_RE.search(line)
            if m:
                self.settings = {"exposure_us": int(m.group(1)), "gain_db": abs(float(m.group(2)))}
            messages.append(line)
        return messages

    def feed_frame(self, frame, now):
        """화면 하나를 받는다. 저장했으면 True."""
        if self.last_save is not None and now - self.last_save < self.every - 1e-9:
            return False
        import cv2
        import numpy as np
        import part_shapes
        if self.seq is None:
            self.out.mkdir(parents=True, exist_ok=True)
            self.seq = next_index(self.out)
        objects = None if self.line is None else part_shapes.parse(self.line)
        name = "%s_%06d" % (self.meta["part_id"], self.seq)
        rgb = np.frombuffer(frame["data"], np.uint8).reshape(frame["height"], frame["width"], 3)
        cv2.imwrite(str(self.out / (name + ".png")), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        rec = dict(self.meta, seq=self.seq, t=now, width=frame["width"], height=frame["height"],
                   blocks=self.line, objects=objects, **self.settings)
        (self.out / (name + ".json")).write_text(json.dumps(rec, ensure_ascii=False, indent=1) + "\n",
                                                 encoding="utf-8")
        self.seq += 1
        self.saved += 1
        if objects is not None and len(objects) == 1:
            self.one += 1
        self.last_save = now
        return True

    def summary(self):
        return {"saved": self.saved, "one_object": self.one}


def run(cam, rec, seconds, now=time.time, sleep=time.sleep):
    """seconds초 동안 보드 줄과 화면을 읽어 rec에 넣는다. 받은 설정·오류 줄을 돌려준다.
    옛 프로토콜은 답이 덜 오면 IOError를 내니 그 번은 넘기고 다음에 다시 묻는다(block_bridge_node.py와 같다)."""
    messages = []
    end = now() + seconds
    while now() < end:
        try:
            messages += rec.feed_text(cam.read_stdout())
            frame = cam.read_frame()
        except IOError:
            frame = None
        if frame is not None:
            rec.feed_frame(frame, now())
        sleep(0.01)
    return messages


def main(argv=None):
    ap = argparse.ArgumentParser(description="종류 인식 학습용 화면 모으기(그림 없는 camera-color.py 화면 + BLOCKS 줄)")
    ap.add_argument("--part", required=True, help="부품 ID. 영문·숫자·하이픈. 예: 4tank-blue, NG-4tank-yellow")
    ap.add_argument("--model", required=True, help="모델 이름: " + ", ".join(MODELS))
    ap.add_argument("--color", required=True, help="/".join(COLORS))
    ap.add_argument("--ng", action="store_true", help="불량품이면 붙인다")
    ap.add_argument("--camera", default="cam1", help="config/devices.json의 카메라 이름")
    ap.add_argument("--seconds", type=float, default=30.0, help="찍는 시간(초)")
    ap.add_argument("--every", type=float, default=0.2, help="저장 간격(초)")
    ap.add_argument("--out", default="", help="저장 폴더. 비우면 dataset/stream/<부품 ID>")
    args = ap.parse_args(argv)
    err = problem(args.part, args.model, args.color)
    if err:
        print(err)
        return 1
    if not 1 <= args.seconds <= 600 or args.every <= 0:
        print("--seconds는 1~600, --every는 0보다 커야 한다")
        return 1

    from camera_link import REBOOT_WAIT, find_camera_port, open_camera
    out = Path(args.out) if args.out else STREAM / args.part
    meta = {"part_id": args.part, "model": args.model, "color": args.color,
            "state": "ng" if args.ng else "ok", "camera": args.camera}
    update_part_record(PARTS / ("%s.json" % args.part), args.part, args.model, args.color, args.ng)
    rec = Recorder(out, meta, args.every)

    class Log:
        info = staticmethod(print)
    try:
        cam, _ = open_camera(find_camera_port(args.camera), "auto", Log)
    except Exception as exc:
        hint = " (셀·라인·팔 도구·OpenMV IDE가 카메라를 쓰고 있으면 닫는다)" if any(
            w in str(exc).lower() for w in ("busy", "lock")) else ""
        print("카메라를 열지 못했다: %s%s" % (exc, hint))
        return 1
    started = time.strftime("%Y%m%d-%H%M%S")
    try:
        cam.stop()
        end = time.time() + REBOOT_WAIT
        while time.time() < end:
            cam.read_stdout()
            time.sleep(0.05)
        cam.exec(board_source(args.camera))
        cam.streaming(True)
        print("%s 찍는 중: %s %s %s, %.0f초, %.2f초마다 → %s" % (
            args.camera, args.part, args.model, args.color, args.seconds, args.every, out))
        for line in run(cam, rec, args.seconds):
            print("카메라: %s" % line)
    finally:
        try:
            cam.stop()
        finally:
            cam.disconnect()

    s = rec.summary()
    out.mkdir(parents=True, exist_ok=True)
    (out / ("session-%s.json" % started)).write_text(json.dumps(dict(
        meta, started=started, seconds=args.seconds, every=args.every, settings=rec.settings, **s),
        ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("저장 %d장, 그 가운데 물건이 하나로 잡힌 장 %d장" % (s["saved"], s["one_object"]))
    if s["saved"] < 100:
        print("100장이 안 된다. 한 번 더 찍는다(같은 명령, 번호는 이어진다)")
        return 2
    if s["one_object"] < s["saved"] * 0.6:
        print("물건이 하나로 잡힌 장이 적다. 부품이 찾는 영역 안에 있는지, 다른 부품이 같이 보이는지 본다")
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
