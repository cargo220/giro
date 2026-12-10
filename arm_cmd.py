#!/usr/bin/env python3
# 사람이 y로 확인한 뒤 팔에게 집어서 놓기를 시키고, 집는 높이와 자리의 벨트 표시를 적는 명령줄 도구다.
# cell.sh로 띄운 컨트롤러 노드를 거치니 ROS 2 환경을 불러온 터미널에서 쓴다. 노드가 높이·보정 범위·벨트 잡기를 검사한다.
#
#   python3 arm_cmd.py arm1 pick 집는자리 place rework        # 저장한 자리에서 집어 저장한 자리에 놓는다
#   python3 arm_cmd.py arm2 pick 블럭 place rework            # 카메라가 보는 블럭(물건도 같은 말)을 집는다
#   python3 arm_cmd.py arm2 --part cyl pick 물건 place roller # 그 부품의 보정 파일·집는 높이를 쓴다
#   python3 arm_cmd.py arm2 pick-z                            # 지금 Z를 그 팔의 pick_z_mm으로 적는다(팔은 안 움직인다)
#   python3 arm_cmd.py arm2 --part cyl pick-z                 # 부품별 집는 높이로 적는다
#   python3 arm_cmd.py arm2 tag poly_drop line2               # 자리가 line2 벨트 위라고 적는다
#   python3 arm_cmd.py arm2 tag poly_drop none                # 표시를 지운다
#   python3 arm_cmd.py arm2 ref pick_cyl                      # 지금 카메라가 본 부품 픽셀을 그 자리의 기준으로 적는다
#   python3 arm_cmd.py arm2 ref pick_cyl 8                    # 허용 px를 8로(기본 6)
#   python3 arm_cmd.py arm2 ref pick_cyl none                 # 기준을 지운다
#   python3 arm_cmd.py arm2 roller                            # 롤러 위 원기둥 상태(roller_occupied)를 보인다
#   python3 arm_cmd.py arm2 roller full                       # 손으로 올렸을 때 "있음"으로 고친다(empty는 "없음")
#   python3 arm_cmd.py arm2 learn 3_under_L                   # 지금 보이는 부품 하나의 모양 지문을 그 종류로 적는다
#   python3 arm_cmd.py arm2 learn 3_under_L 30                # 30장 모은다(기본 15)
#   python3 arm_cmd.py arm2 sort                              # 보이는 부품의 종류를 골라, 그 종류의 집는 자세 → 놓을 자리
#
# 부품 구별(parts_table.py, config/parts.json): 카메라 줄의 이름(색 이름이면 그 색만 후보)과 모양 값으로 종류를 고른다.
# sort는 고른 종류의 pick·place로 pick 명령과 같은 일을 한다(카메라 기준 확인·옮겨 잡기·롤러 상태 검사 포함).
# 헷갈리거나 어느 종류와도 멀면 집지 않는다.
#
# 저장한 자리로 집기(카메라 기준)
#   라인 자동 정렬이 부품을 늘 같은 자리에 세우면, 팔은 그 자리에서 저장한 자세로 집는다(카메라 → 팔 보정 없이).
#   벨트는 부품을 앞뒤로만 옮기니 옆(벨트 폭) 자리는 맞춰 주지 못한다. 그래서 자세를 저장할 때 카메라가 본
#   부품 픽셀을 ref로 적어 두고, pick <그 자리> 때 지금 부품이 그 픽셀에서 tol_px 넘게 벗어나 있으면 보내지 않는다.
#   tol_px 안에서 비켜 있으면 비킨 만큼 저장한 자리를 옮겨 잡는다(그 팔에 belt_dir_arm이 있을 때, 노드가 10 mm까지 받음).
#     벨트 방향 mm = 벨트 방향 픽셀 차이 / |px_per_mm|(그 라인 line.yaml), 옆 mm = 옆 픽셀 차이 / |px_per_mm|
#     팔 쪽 방향: belt_dir_arm = 벨트 D+가 팔 X·Y로 가는 방향, 옆은 그와 수직(camera_mirror면 위에서 내려다본 카메라라 뒤집힘)
#
# 종료 코드 0은 성공, 1은 거절·실패·취소다. 표준 입력이 터미널이 아니면 팔에 아무것도 보내지 않는다.
# 블럭을 집을 때는 y를 받은 뒤 블럭을 한 번 더 보고, 확인한 픽셀에서 3 px 넘게 움직였으면 보내지 않는다.
# 작업이 끝나기를 기다리는 중 Ctrl+C를 누르면 그 팔에 stop을 보낸다(남은 단계를 버리고, 이미 보낸 한 이동은
# 끝까지 간다). 비상 정지는 컨트롤러의 정지 버튼이다.

import argparse
import copy
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent

DONE_WAIT_SEC = 60.0        # 작업이 끝났다는 done을 기다리는 최대 시간
STABLE_WAIT_SEC = 2.0       # 블럭이 안정되길 기다리는 최대 시간
STOP_ACK_SEC = 1.0          # stop을 보낸 뒤 노드가 받았다는 done을 기다리는 시간
MOVED_PX = 3.0              # y를 받은 뒤 블럭이 이만큼(px) 넘게 움직였으면 보내지 않는다
REF_TOL_PX = 6.0            # 저장한 자리로 집을 때 부품이 기준 픽셀에서 이만큼 넘게 벗어나면 보내지 않는다(원기둥 약 4.6 mm)
CAMERA_SILENT = ("카메라에서 /blocks 줄이 하나도 오지 않았다. 카메라 스크립트가 멈췄을 수 있다."
                 " 런치 로그에 'Frame capture has timed out' 같은 카메라 오류가 있으면 셀을 다시 띄운다")
BLOCK_WORDS = ("블럭", "물건")
STOP_SENT = object()        # wait_done_or_stop이 Ctrl+C로 stop을 보냈다는 표시


def pick_spec(arg, poses, blocks, calib, pick_z, camera_line, notes=None):
    """pick에 넣을 사전. 저장한 자리 이름이면 {"name"}, 블럭·물건이면 보정으로 바꾼 좌표다. 거절은 ValueError(이유).
    보정 파일이 벨트 중앙 집기(center_tol_mm)면 옆 위치를 벨트 중앙선 위로 옮긴다. 알릴 말은 notes에 넣는다."""
    if arg not in BLOCK_WORDS:
        if arg not in poses:
            raise ValueError("저장한 자리 '%s'가 없다" % arg)
        return {"name": arg}
    if not blocks:
        raise ValueError("카메라에 블럭이 안 보인다")
    if len(blocks) > 1:
        raise ValueError("블럭이 %d개 보인다. 하나만 둔다" % len(blocks))
    if calib is None:
        raise ValueError("보정 파일이 없다. calib_arm.py로 먼저 보정한다")
    if pick_z is None:
        raise ValueError("이 팔의 pick_z_mm이 없다. 팔 끝을 집는 높이에 두고 pick-z로 적는다")
    import arm_calib
    _, u, v = blocks[0]
    x, y, side = arm_calib.pick_xy(calib, u, v)
    if side is not None and notes is not None:
        notes.append("벨트 중앙 집기: 물건 가운데가 중앙선에서 %+.1f mm라 중앙선 위로 옮겨 잡는다" % side)
    spec = {"x": x, "y": y, "z": float(pick_z)}
    if camera_line is not None:
        spec["belt"] = camera_line
    return spec


def set_tag(poses, arm, name, line):
    """그 자리에 "belt"를 적거나(line이 None이면 지운다) 고친 새 사전을 돌려준다. 없는 자리는 ValueError."""
    if name not in poses.get(arm, {}):
        raise ValueError("%s에 저장한 자리 '%s'가 없다" % (arm, name))
    out = copy.deepcopy(poses)
    if line is None:
        out[arm][name].pop("belt", None)
    else:
        out[arm][name]["belt"] = line
    return out


def set_ref(poses, arm, name, ref):
    """그 자리에 카메라 기준 픽셀 ref({"line", "u", "v", "tol_px"})를 적거나(None이면 지운다) 고친 새 사전."""
    if name not in poses.get(arm, {}):
        raise ValueError("%s에 저장한 자리 '%s'가 없다" % (arm, name))
    out = copy.deepcopy(poses)
    if ref is None:
        out[arm][name].pop("camera_ref", None)
    else:
        out[arm][name]["camera_ref"] = ref
    return out


def check_ref(ref, got):
    """저장한 자리의 카메라 기준 ref와 지금 본 부품 got(Blocks.stable()의 결과)을 견준다. 맞으면 None, 아니면 이유."""
    if isinstance(got, str):
        return "저장한 자리의 기준 픽셀과 견줄 부품을 보지 못했다: %s. 팔이 화면을 가리지 않는지 본다" % got
    _, u, v = got
    du, dv = u - ref["u"], v - ref["v"]
    tol = ref.get("tol_px", REF_TOL_PX)
    if abs(du) > tol or abs(dv) > tol:
        return ("부품 (%d, %d)이 자세를 저장할 때 자리 (%d, %d)에서 (%+d, %+d) px 벗어나 있다(허용 %g px)."
                " 저장한 자세로는 가운데를 못 잡으니 보내지 않는다. 옆으로 벗어났으면 부품을 벨트 가운데로 다시 놓고,"
                " 앞뒤로 벗어났으면 라인 정렬(hold)이 끝났는지 본다" % (u, v, ref["u"], ref["v"], du, dv, tol))
    return None


def line_params(line_name):
    """그 라인 자동 정렬 설정 사전(axis, px_per_mm …). config/devices.json의 그 라인 params 파일이다."""
    import devices
    import yaml
    with open(ROOT / devices.line(line_name)["params"], encoding="utf-8") as f:
        return yaml.safe_load(f)["line_controller"]["ros__parameters"]


def stop_gap(got, line_cfg):
    """보인 부품(이름, u, v, …) 여러 장의 가운데값이 라인의 자동 정렬 자리에서 벨트 방향으로 비킨 픽셀과 그 자리.
    라인 설정에 정렬 자리가 없으면 (None, None)이다."""
    i, key = (1, "center_x") if line_cfg.get("axis", "y") == "x" else (2, "center_y")
    if key not in line_cfg or not got:
        return None, None
    vals = sorted(float(g[i]) for g in got)
    target = float(line_cfg[key])
    return vals[len(vals) // 2] - target, target


def plan_ref_offset(ref, seen, line_cfg, belt_dir_arm, mirror=True, max_mm=None):
    """저장한 자리로 집을 때, 카메라로 본 부품 seen(Blocks.stable()의 결과)과 기준 ref로 옮겨 잡을 offset
    ({"x","y"} mm 또는 None)과 알릴 말 목록을 돌려준다.
    막지 않는다(Lee 2026-12-10: 실패하면 실패지 막지 않는다). 기준에서 벗어나면 알리고, 옮길 거리가 옮겨 잡기 한도
    (cell_jobs.MAX_OFFSET_MM) 안이면 맞춰 집는다. 부품을 못 봤거나 한도를 넘으면 저장한 자세 그대로 집는다.
    보낼지는 확인 화면의 y가 정한다."""
    if max_mm is None:
        from cell_jobs import MAX_OFFSET_MM as max_mm
    if isinstance(seen, str):
        return None, ["주의: 카메라로 부품을 확인하지 못했다(%s). 저장한 자세 그대로 집는다" % seen]
    _, u, v = seen
    du, dv = u - ref["u"], v - ref["v"]
    tol = ref.get("tol_px", REF_TOL_PX)
    if abs(du) <= tol and abs(dv) <= tol:
        msgs = ["카메라 확인: 부품 (%d, %d)이 기준 자리 (%d, %d) 안에 있다" % (u, v, ref["u"], ref["v"])]
    else:
        msgs = ["주의: 부품 (%d, %d)이 기준 자리 (%d, %d)에서 (%+d, %+d) px 벗어나 있다(허용 %g px). 앞뒤로 벗어났으면"
                " 라인 정렬(hold)이 끝났는지 본다" % (u, v, ref["u"], ref["v"], du, dv, tol)]
    if not belt_dir_arm:
        msgs.append("옮겨 잡기 없음: config/arms.json에 belt_dir_arm이 없어 저장한 자세 그대로 집는다")
        return None, msgs
    dx, dy, along, side = ref_offset(ref, seen, line_cfg, belt_dir_arm, mirror)
    if math.hypot(dx, dy) > max_mm:
        msgs.append("주의: 옮길 거리 %.1f mm(벨트 방향 %+.1f, 옆 %+.1f)가 옮겨 잡기 한도 %.0f mm를 넘어 저장한 자세 그대로 집는다"
                    % (math.hypot(dx, dy), along, side, max_mm))
        return None, msgs
    msgs.append("옮겨 잡기: 기준에서 벨트 방향 %+.1f mm, 옆 %+.1f mm 비켜 있어 팔을 X %+.1f Y %+.1f mm 옮긴다"
                % (along, side, dx, dy))
    return {"x": round(dx, 2), "y": round(dy, 2)}, msgs


def ref_offset(ref, got, line_cfg, belt_dir_arm, mirror=True):
    """카메라가 본 부품 got(이름, u, v)이 기준 ref에서 비킨 만큼 저장한 자리를 옮길 팔 (dx, dy)와
    그 벨트 방향 mm(D+가 +), 옆 mm를 돌려준다. 픽셀 크기는 라인의 px_per_mm로 벨트 방향·옆 모두 같다고 본다."""
    _, u, v = got
    du, dv = u - ref["u"], v - ref["v"]
    ppm = float(line_cfg["px_per_mm"])
    sign = 1.0 if ppm > 0 else -1.0
    pb = (sign, 0.0) if line_cfg.get("axis", "y") == "x" else (0.0, sign)   # 벨트 D+ 방향(픽셀)
    pl = (-pb[1], pb[0])                                                  # 그 왼쪽 수직(픽셀)
    n = math.hypot(*belt_dir_arm)
    ab = (belt_dir_arm[0] / n, belt_dir_arm[1] / n)                       # 벨트 D+ 방향(팔)
    rot = (-ab[1], ab[0])
    # 위에서 내려다본 카메라는 화면(아래가 +v)과 팔 좌표의 손잡이 방향이 반대라 옆 방향이 뒤집힌다
    al = (-rot[0], -rot[1]) if mirror else rot
    along = (du * pb[0] + dv * pb[1]) / abs(ppm)
    side = (du * pl[0] + dv * pl[1]) / abs(ppm)
    return along * ab[0] + side * al[0], along * ab[1] + side * al[1], along, side


class ShapeReader:
    """라인의 /blocks 줄을 그대로 모은다. 물건이 하나만 보인 줄의 (이름, u, v, 모양 값)을 돌려준다."""

    def __init__(self, link, namespace=""):
        from collections import deque
        from std_msgs.msg import String
        self.q = deque()
        self.lines = 0      # 받은 줄 수. 0이면 카메라가 멈춘 것이다(물건이 없어도 줄은 온다)
        topic = ("/%s/blocks" % namespace.strip("/")) if namespace else "/blocks"
        link.node.create_subscription(String, topic, lambda m: self.q.append(m.data), 10)

    def collect(self, n, timeout):
        """물건이 하나만 보인 줄을 n개 모은다(timeout초 안에 모자라면 있는 만큼). 둘 이상 보인 줄 수도 돌려준다."""
        import part_shapes
        got, many = [], 0
        end = time.monotonic() + timeout
        while len(got) < n and time.monotonic() < end:
            while self.q:
                self.lines = getattr(self, "lines", 0) + 1
                objs = part_shapes.parse(self.q.popleft())
                if len(objs) == 1:
                    o = objs[0]
                    got.append((o["name"], o["u"], o["v"], o["shape"]))
                elif len(objs) > 1:
                    many += 1
            time.sleep(0.02)
        return got, many


def majority(names):
    """가장 많이 나온 이름. 색 이름이 프레임마다 흔들려도 많이 나온 쪽을 쓴다."""
    return max(set(names), key=names.count) if names else None


def wait_stable(rb, wait=None):
    """RosBlocks에서 흔들림 없는 블럭 하나를 기다린다. (이름, u, v)나 이유(글)."""
    end = time.monotonic() + (STABLE_WAIT_SEC if wait is None else wait)
    while True:
        rb.poll()
        got = rb.stable()
        if not isinstance(got, str):
            return got
        if time.monotonic() >= end:
            return CAMERA_SILENT if getattr(rb, "lines", None) == 0 else got
        time.sleep(0.05)


def _spot(name, poses):
    """저장한 자리 이름 뒤에 좌표·높이와 벨트 표시를 붙인다. poses에 없으면 이름만이다."""
    rec = (poses or {}).get(name)
    if not rec:
        return name
    p = rec["pose"]
    extra = ", 벨트 %s" % rec["belt"] if rec.get("belt") else ""
    if rec.get("camera_ref"):
        r = rec["camera_ref"]
        extra += ", 카메라 기준 (%d, %d)±%g px" % (r["u"], r["v"], r.get("tol_px", REF_TOL_PX))
    return "%s(X %.1f Y %.1f Z %.1f%s)" % (name, p["x"], p["y"], p["z"], extra)


def describe(cmd, arm="", block="", poses=None):
    """확인 화면 한 줄. block은 카메라가 잡은 블럭 이름, poses는 그 팔의 저장한 자리 사전이다."""
    pick, place = cmd["pick"], cmd["place"]["name"]
    if "name" in pick:
        what = "%s 자리에서" % _spot(pick["name"], poses)
        if pick.get("offset"):
            what = "%s 자리를 X %+.1f Y %+.1f mm 옮겨" % (_spot(pick["name"], poses), pick["offset"]["x"], pick["offset"]["y"])
    else:
        what = "블럭%s → X %.1f Y %.1f Z %.1f" % (" " + block if block else "", pick["x"], pick["y"], pick["z"])
        if pick.get("belt"):
            what += " 벨트 %s" % pick["belt"]
        if pick.get("part"):
            what += " 부품 %s" % pick["part"]
    text = "%s 집어서 %s에 놓는다" % (what, _spot(place, poses))
    return "%s: %s" % (arm, text) if arm else text


def resolve_pick_z(value, part):
    """pick_z_mm(숫자 또는 부품 이름별 사전)에서 그 부품의 높이. 사전에 없는 부품은 추측하지 않고 None이다."""
    if isinstance(value, dict):
        return value.get(part)
    return value


def update_pick_z(value, part, z):
    """pick_z_mm에 z를 적은 새 값. 부품을 주면 사전으로 바꾸고, 부품이 없고 사전이 아니면 숫자 그대로다."""
    if part:
        out = dict(value) if isinstance(value, dict) else ({} if value is None else {"": value})
        out[part] = z
        return out
    if isinstance(value, dict):
        return dict(value, **{"": z})
    return z


def recheck_block(got, confirmed, tol=MOVED_PX):
    """y를 받은 뒤 다시 본 블럭(got: Blocks.stable()의 결과)이 확인한 블럭(이름, u, v)과 같은 자리면 None,
    아니면 보내지 않는 이유다."""
    if isinstance(got, str):
        return "확인한 뒤 블럭을 다시 보니 %s. 보내지 않는다" % got
    name, u, v = got
    name0, u0, v0 = confirmed
    if name != name0:
        return "확인한 뒤 보이는 블럭이 %s에서 %s로 바뀌었다. 보내지 않는다" % (name0, name)
    moved = math.hypot(u - u0, v - v0)
    if moved > tol:
        return "확인한 뒤 블럭이 %.1f px 움직였다((%d, %d) → (%d, %d)). 보내지 않는다" % (moved, u0, v0, u, v)
    return None


def wait_done_or_stop(arm, cid, timeout, say=print):
    """작업의 done을 기다려 돌려준다(시간 안에 없으면 None). 기다리는 중 Ctrl+C가 오면 그 팔에 stop을
    한 번 보내고, 노드가 받았는지 잠깐 본 뒤 알리고 STOP_SENT를 돌려준다."""
    try:
        return arm.wait_done(cid, timeout)
    except KeyboardInterrupt:
        pass
    stop_id = arm.send({"op": "stop"})
    try:
        ack = arm.wait_done(stop_id, STOP_ACK_SEC)
    except KeyboardInterrupt:
        ack = None
    say("Ctrl+C: %s에 stop을 보냈다%s. 남은 단계는 버리고, 이미 보낸 한 이동은 끝까지 간다."
        " 비상 정지는 컨트롤러의 정지 버튼이다" % (arm.name, "" if ack else "(노드가 받았다는 답은 아직 없다)"))
    return STOP_SENT


# ----- 명령 -----
def parse(argv):
    ap = argparse.ArgumentParser(description="팔에게 집어서 놓기를 시키고 집는 높이·자리 벨트를 적는다.")
    ap.add_argument("arm", help="팔 이름(arm1, arm2)")
    ap.add_argument("--part", default="", help="부품 이름. 그 부품의 보정 파일과 집는 높이를 쓴다(기본은 부품 구분 없음)")
    ap.add_argument("words", nargs="+",
                    help="pick <자리|블럭|물건> place <자리> | pick-z | tag <자리> <라인|none> | ref <자리> [허용px|none]"
                         " | roller [full|empty] | learn <종류> [장수] | sort")
    return ap.parse_args(argv)


def cmd_tag(args, cfg):
    import arm_teleop
    import devices
    if len(args.words) != 3:
        print("쓰는 법: arm_cmd.py <팔> tag <자리> <라인|none>")
        return 1
    _, name, line = args.words
    line = None if line == "none" else line
    if line is not None and line not in devices.load().get("lines", {}):
        print("라인 '%s'가 config/devices.json에 없다" % line)
        return 1
    try:
        poses = set_tag(arm_teleop.load_poses(), args.arm, name, line)
    except ValueError as e:
        print(e)
        return 1
    arm_teleop.save_poses(poses)
    print("%s의 %s: %s" % (args.arm, name, "벨트 %s" % line if line else "벨트 표시를 지웠다"))
    return 0


def read_shapes(args, cfg, n, timeout):
    """그 팔 컨트롤러 라인의 카메라에서 물건 하나의 모양 값 n장. ([(이름, u, v, 모양 값)], 둘 이상 보인 줄 수)나 (None, 이유)."""
    import devices
    from arm_ros import open_ros_arms
    _, line = devices.line_for_controller(cfg["arms"][args.arm].get("controller"))
    if line is None:
        return None, "%s의 컨트롤러를 쓰는 라인이 없다" % args.arm
    link, _ = open_ros_arms(cfg, only=args.arm)
    try:
        reader = ShapeReader(link, line.get("namespace", ""))
        got, many = reader.collect(n, timeout)
    finally:
        link.close()
    if not reader.lines:
        return None, CAMERA_SILENT
    return got, many


def cmd_learn(args, cfg):
    """지금 보이는 부품 하나의 모양 지문을 그 종류로 부품 표(config/parts.json)에 적는다. 팔은 움직이지 않는다."""
    import parts_table
    if len(args.words) not in (2, 3):
        print("쓰는 법: arm_cmd.py <팔> learn <종류> [장수]")
        return 1
    kind = args.words[1]
    try:
        n = int(args.words[2]) if len(args.words) == 3 else 15
    except ValueError:
        print("장수는 숫자다: %s" % args.words[2])
        return 1
    if not 5 <= n <= 200:
        print("장수는 5~200이다")
        return 1
    got, many = read_shapes(args, cfg, n, timeout=max(10.0, n * 0.3))
    if got is None:
        print(many)
        return 1
    if len(got) < 5 or not any(g[3] for g in got):
        print("부품 하나를 %d장밖에 못 봤다(둘 이상 보인 줄 %d). 팔을 화면 밖으로 치우고 부품 하나만 둔다."
              " 모양 값이 없으면 camera-obj.py가 모양 값을 내는지 본다" % (len(got), many))
        return 1
    # sort는 자동 정렬로 세운 자리에서 본 모양으로 고른다. 다른 자리에서 가르치면 모양 값이 달라지고,
    # 손으로 놓은 부품은 찾는 영역 끝에 걸려 잘리기도 한다(2026-12-10 빨강 부품이 영역 위로 나가 잘림).
    import devices
    line_name, _ = devices.line_for_controller(cfg["arms"][args.arm].get("controller"))
    gap, target = stop_gap(got, line_params(line_name)) if line_name else (None, None)
    if gap is not None and abs(gap) > REF_TOL_PX:
        print("부품이 %s 자동 정렬 자리에 서 있지 않다(벨트 방향 %+.0f px, 정렬 자리 %.0f). 자동 정렬로 세운 뒤 가르친다."
              " 손으로 놓으면 찾는 영역 끝에 걸려 잘리기도 한다" % (line_name, gap, target))
        return 1
    color = majority([g[0] for g in got])
    table = parts_table.learn(parts_table.load(), kind, color, [g[3] for g in got])
    parts_table.save(table)
    e = table["parts"][kind]
    print("%s를 적었다: 색 %s, %d장, 집기 %s, 놓기 %s" % (kind, e["color"] or "-", e["samples"], e["pick"], e["place"]))
    print(parts_table.describe({"parts": {kind: e}}))
    print("다음: 이 부품을 자동 정렬로 세운 채 집는 자세를 %s로 저장하고 arm_cmd.py %s ref %s" % (e["pick"], args.arm, e["pick"]))
    if not e.get("look"):
        print("생김새도 적어 두면 어느 부품인지 알아보기 쉽다: python3 parts_table.py look %s <예: 빨강 H 모양>" % kind)
    return 0


def cmd_sort(args, cfg):
    """보이는 부품의 종류를 골라, 그 종류의 집는 자세에서 집어 놓을 자리에 놓는다(pick 명령으로 넘긴다)."""
    import arm_teleop
    import parts_table
    import part_shapes
    if len(args.words) != 1:
        print("쓰는 법: arm_cmd.py <팔> sort")
        return 1
    got, many = read_shapes(args, cfg, 10, timeout=5.0)
    if got is None:
        print(many)
        return 1
    if len(got) < 5:
        print("부품 하나를 %d장밖에 못 봤다(둘 이상 보인 줄 %d). 부품 하나만 두고 팔을 화면 밖으로 치운다" % (len(got), many))
        return 1
    name = majority([g[0] for g in got])
    shape = {k: m for k, (m, _sd) in part_shapes.summarize([g[3] for g in got]).items()}
    table = parts_table.load()
    kind, why, ranked = parts_table.classify(table, name, shape)
    print("구별: 카메라 이름 %s, 가까운 종류 %s" % (name, ", ".join("%s %.1f" % (k, d) for d, k in ranked[:3]) or "-"))
    if kind is None:
        print("종류를 고르지 못해 집지 않는다: %s" % why)
        return 1
    entry = table["parts"][kind]
    poses = arm_teleop.load_poses().get(args.arm, {})
    for spot in (entry["pick"], entry["place"]):
        if spot not in poses:
            print("%s의 자리 '%s'가 %s에 저장돼 있지 않다. 먼저 가르친다" % (kind, spot, args.arm))
            return 1
    print("종류 %s → %s에서 집어 %s에 놓는다" % (parts_table.name_with_look(table, kind), entry["pick"], entry["place"]))
    args.words = ["pick", entry["pick"], "place", entry["place"]]
    return cmd_pick_place(args, cfg)


def cmd_roller(args, cfg):
    """롤러 위 원기둥 상태(roller_occupied)를 보이거나 고친다. 팔은 움직이지 않는다."""
    import cell_state
    if len(args.words) == 1:
        print(cell_state.describe(cell_state.load()))
        return 0
    if len(args.words) != 2 or args.words[1] not in ("full", "empty"):
        print("쓰는 법: arm_cmd.py <팔> roller [full|empty]")
        return 1
    state = cell_state.set_roller(args.words[1] == "full", "사람(arm_cmd %s)" % args.arm)
    print(cell_state.describe(state))
    return 0


def cmd_ref(args, cfg):
    """지금 카메라가 본 부품 픽셀을 저장한 자리의 기준으로 적는다. 팔은 움직이지 않는다."""
    import arm_teleop
    import devices
    from arm_ros import RosBlocks, open_ros_arms
    if len(args.words) not in (2, 3):
        print("쓰는 법: arm_cmd.py <팔> ref <자리> [허용px|none]")
        return 1
    name = args.words[1]
    opt = args.words[2] if len(args.words) == 3 else None
    poses = arm_teleop.load_poses()
    if opt == "none":
        try:
            arm_teleop.save_poses(set_ref(poses, args.arm, name, None))
        except ValueError as e:
            print(e)
            return 1
        print("%s의 %s: 카메라 기준을 지웠다" % (args.arm, name))
        return 0
    try:
        tol = REF_TOL_PX if opt is None else float(opt)
    except ValueError:
        print("허용 px는 숫자다: %s" % opt)
        return 1
    if not 1 <= tol <= 30:
        print("허용 px는 1~30이다: %g" % tol)
        return 1
    if name not in poses.get(args.arm, {}):
        print("%s에 저장한 자리 '%s'가 없다" % (args.arm, name))
        return 1
    line_name, line = devices.line_for_controller(cfg["arms"][args.arm].get("controller"))
    if line is None:
        print("%s의 컨트롤러를 쓰는 라인이 없다" % args.arm)
        return 1
    link, _ = open_ros_arms(cfg, only=args.arm)
    try:
        got = wait_stable(RosBlocks(link, line.get("namespace", "")))
    finally:
        link.close()
    if isinstance(got, str):
        print("부품을 잡지 못했다: %s. 팔을 화면 밖으로 치우고 부품 하나만 둔다" % got)
        return 1
    _, u, v = got
    ref = {"line": line_name, "u": u, "v": v, "tol_px": tol,
           "time": time.strftime("%Y-%m-%dT%H:%M:%S%z")}
    arm_teleop.save_poses(set_ref(poses, args.arm, name, ref))
    print("%s의 %s: 카메라 기준 (%d, %d), 허용 %g px (%s)" % (args.arm, name, u, v, tol, line_name))
    return 0


def cmd_pick_z(args, cfg):
    import mirobot
    from arm_ros import open_ros_arms
    import arm_teleop
    link, arms = open_ros_arms(cfg, only=args.arm)
    try:
        arm = arms[args.arm]
        if not arm_teleop.wait_for_node(arm):
            print("컨트롤러 노드가 없다. cell.sh로 띄웠는지 본다")
            return 1
        z = round(float(arm.status()["pose"]["z"]), 2)
    finally:
        link.close()
    cur = cfg["arms"][args.arm].get("pick_z_mm")
    cfg["arms"][args.arm]["pick_z_mm"] = update_pick_z(cur, args.part, z)
    mirobot.save_config(cfg)
    print("%s의 pick_z_mm%s = %.2f" % (args.arm, " (%s)" % args.part if args.part else "", z))
    return 0


def cmd_pick_place(args, cfg):
    import arm_calib
    import arm_teleop
    import devices
    import mirobot
    from arm_ros import RosBlocks, open_ros_arms
    if len(args.words) != 4 or args.words[2] != "place":
        print("쓰는 법: arm_cmd.py <팔> pick <자리|블럭|물건> place <자리>")
        return 1
    target, place = args.words[1], args.words[3]
    poses = arm_teleop.load_poses().get(args.arm, {})
    if place not in poses:
        print("놓을 자리 '%s'가 %s에 없다" % (place, args.arm))
        return 1
    if not sys.stdin.isatty():
        print("터미널이 아니라서 보내지 않는다. 사람이 y로 확인해야 한다")
        return 1
    line_name, line = devices.line_for_controller(cfg["arms"][args.arm].get("controller"))
    # rclpy의 Ctrl+C 처리기를 깔지 않는다. 깔면 Ctrl+C에 ROS가 닫혀 stop을 보낼 수 없다.
    link, arms = open_ros_arms(cfg, only=args.arm, signals=False)
    try:
        arm = arms[args.arm]
        if not arm_teleop.wait_for_node(arm):
            print("컨트롤러 노드가 없다. cell.sh로 띄웠는지 본다")
            return 1
        blocks, block_name, calib, pick_z = None, "", None, None
        if target in BLOCK_WORDS:
            if line is None:
                print("%s의 컨트롤러를 쓰는 라인이 없다" % args.arm)
                return 1
            calib = arm_calib.load(arm_calib.calib_path(args.arm, line["camera"], args.part))
            pick_z = resolve_pick_z(mirobot.arm_setting(cfg, args.arm, "pick_z_mm"), args.part)
            rb = RosBlocks(link, line.get("namespace", ""))
            end = time.monotonic() + STABLE_WAIT_SEC
            while True:
                rb.poll()
                got = rb.stable()
                if not isinstance(got, str) or time.monotonic() >= end:
                    break
                time.sleep(0.05)
            if isinstance(got, str):
                print("블럭이 흔들리거나 여러 개다: %s" % got)
                return 1
            blocks, block_name = [got], got[0]
        ref = poses.get(target, {}).get("camera_ref") if target not in BLOCK_WORDS else None
        if ref:
            # 저장한 자리로 집는다. 부품이 그 자세를 저장할 때와 같은 자리에 있는지 카메라로 본다.
            try:
                ref_line = devices.line(ref["line"])
            except Exception as e:
                print("카메라 기준의 라인을 찾지 못했다: %s" % e)
                return 1
            rb = RosBlocks(link, ref_line.get("namespace", ""))
            seen = wait_stable(rb)
            offset, msgs = plan_ref_offset(ref, seen, line_params(ref["line"]),
                                           mirobot.arm_setting(cfg, args.arm, "belt_dir_arm"),
                                           mirobot.arm_setting(cfg, args.arm, "camera_mirror", True))
            for m in msgs:
                print(m)
        notes = []
        try:
            pick = pick_spec(target, poses, blocks, calib, pick_z, line_name, notes)
        except ValueError as e:
            print(e)
            return 1
        for note in notes:
            print(note)
        if args.part and "name" not in pick:
            pick["part"] = args.part
        if ref and offset and (abs(offset["x"]) >= 0.05 or abs(offset["y"]) >= 0.05):
            pick["offset"] = offset
        cmd = {"op": "pick_place", "pick": pick, "place": {"name": place}}
        import cell_state
        occupied = cell_state.load()["roller_occupied"]
        why, after = cell_state.roller_rule(cmd, occupied)
        if why:
            print(why)
            return 1
        print(describe(cmd, args.arm, block_name, poses))
        if after is not None:
            print("롤러 위 원기둥: %s → 성공하면 %s" % ("있음" if occupied else "없음", "있음" if after else "없음"))
        if input("보낼까? y를 누르면 팔이 움직인다 [y/N] ").strip().lower() != "y":
            print("취소")
            return 1
        if blocks is not None:
            # 확인을 받는 동안 블럭이 움직였을 수 있다. 다시 보고 같은 자리일 때만 보낸다.
            rb.poll()
            why = recheck_block(rb.stable(), blocks[0])
            if why is not None:
                print(why)
                return 1
        if ref and not isinstance(seen, str):
            # 막지 않고 알리기만 한다. 옮겨 잡기는 확인할 때 값 그대로 보낸다.
            rb.poll()
            again = rb.stable()
            if isinstance(again, str):
                print("주의: 확인한 뒤 부품을 다시 보지 못했다(%s). 그대로 보낸다" % again)
            elif math.hypot(again[1] - seen[1], again[2] - seen[2]) > MOVED_PX:
                print("주의: 확인한 뒤 부품이 (%d, %d) → (%d, %d)로 움직였다. 확인할 때 값으로 그대로 보낸다"
                      % (seen[1], seen[2], again[1], again[2]))
        done = wait_done_or_stop(arm, arm.send(cmd), DONE_WAIT_SEC)
    finally:
        link.close()
    if done is STOP_SENT:
        return 1
    if done is None:
        print("%d초 안에 끝났다는 답이 없다. 팔 상태를 직접 본다" % DONE_WAIT_SEC)
        return 1
    if done.get("ok"):
        print("끝")
        return 0
    print(done.get("reason") or "작업 실패")
    return 1


def main(argv=None):
    import mirobot
    args = parse(argv)
    cfg = mirobot.load_config()
    if args.arm not in cfg.get("arms", {}):
        print("팔 '%s'가 config/arms.json에 없다" % args.arm)
        return 1
    verb = args.words[0]
    if verb == "tag":
        return cmd_tag(args, cfg)
    if verb == "pick-z":
        return cmd_pick_z(args, cfg)
    if verb == "pick":
        return cmd_pick_place(args, cfg)
    if verb == "ref":
        return cmd_ref(args, cfg)
    if verb == "roller":
        return cmd_roller(args, cfg)
    if verb == "learn":
        return cmd_learn(args, cfg)
    if verb == "sort":
        return cmd_sort(args, cfg)
    print("모르는 명령 '%s'. pick, pick-z, tag, ref, roller, learn, sort 중 하나다" % verb)
    return 1


if __name__ == "__main__":
    sys.exit(main())
