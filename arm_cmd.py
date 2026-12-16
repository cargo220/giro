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

DONE_WAIT_SEC = 600.0       # 작업이 끝났다는 done을 기다리는 최대 시간. 팔 이동에는 시간 제한이 없고(셀이 멈춤만 실패로 본다) 이것은 노드가 죽었을 때만 걸린다(2026-12-15 60 → 600)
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
                         " | roller [full|empty] | learn <종류> [장수] | sort [loop [nojudge] [noline2]]")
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
    if args.words[:2] == ["sort", "loop"] and set(args.words[2:]) <= {"nojudge", "noline2"}:
        return cmd_sort_loop(args, cfg)
    if len(args.words) != 1:
        print("쓰는 법: arm_cmd.py <팔> sort [loop [nojudge] [noline2]]")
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
    if not shape:
        print(NO_SHAPE)
        return 1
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
    args.item = part_item(kind, entry, name)
    return cmd_pick_place(args, cfg)


# ---------- sort loop: 부품이 정렬 자리에 설 때마다 구별해서 옮긴다 ----------
#
#   python3 arm_cmd.py arm2 sort loop
#
# 처음 한 번만 y로 확인받고, 그다음부터는 라인이 부품을 세울(hold) 때마다 알아서 한다(2026-12-10 Lee). Ctrl+C로 끝낸다.
#   - 패널: 그 종류의 집는 자세로 집어 놓을 자리(벨트 2의 poly_drop)에 놓는다. 셀이 성공한 작업을 벨트 2 순서 기록에 적는다.
#   - 원기둥: 롤러가 비었으면 롤러에 올리고 팔을 치울 자리(PARK_SPOT)로 비킨다. 라인이 한 바퀴 다 돌 때까지 벨트를 돌린다.
#     롤러가 찼고 검사가 남았으면 line/reverse를 보내 라인이 벨트를 뒤로 돌려 검사를 마치게 한다.
#     검사가 끝났으면 그 사진 폴더(line/inspect_photos)를 판정(cylinder_judge.Judge)해서 놓을 자리를 정한다.
#       정상 → 바구니(CYL_BASKET), 불량 → 불량 자리(CYL_NG).
#       모름 가운데 한 바퀴 더 보면 정할 수 있는 것(빈 각도, 장 수 모자람, 한 장만 넘음, 이 검사의 사진이 없음, 판정 오류)은
#       line/reinspect로 한 바퀴 더 본다(RELOOK_MAX번). 다시 봐도 모름이거나 다시 봐도 같은 모름(화면 상태 bad, 기준값 없음)이면
#       불량 자리에 둔다(사람이 다시 본다). 한 번도 제대로 보지 않은 원기둥을 정상 바구니로 보내지 않는다(12-15 검증).
#       판정을 아예 쓸 수 없을 때(모델 없음, nojudge, 사진 도구가 없음)만 예전처럼 바구니로 옮기고 알린다.
#     그 자리로 롤러 원기둥을 옮긴 뒤 기다리던 원기둥을 올린다.
#   - 부품이 서 있지 않을 때도, 롤러 검사가 끝났으면 롤러 원기둥을 판정해 옮긴다.
#   - 종류를 모르면 집지 않고 알린 뒤 그 부품이 치워지기를 기다린다. 작업이 실패하면 멈춘다(사람이 본다).
#   python3 arm_cmd.py arm2 sort loop nojudge     # 판정하지 않고 검사를 마친 원기둥을 모두 바구니로(예전 방식)
#   python3 arm_cmd.py arm2 sort loop noline2     # line2(arm1)는 돌리지 않는다. 없으면 line2 노드가 떠 있을 때 같이 돌린다:
#                                                 #   앞뒤 촬영을 마친 패널이 서면 그 사진으로 판정해(panel_judge, models/panel_judge.json)
#                                                 #   순서 기록 맨 앞 종류의 자세로 집어 정상은 basket_poly, 불량·모름은 basket_ng로.
#                                                 #   U처럼 기준값이 없는 모양과 nojudge면 basket_poly로
PARK_SPOT = "park"              # 롤러에 올린 뒤 팔을 치울 자리(카메라가 롤러를 보게)
CYL_BASKET = "basket_cyl"       # 정상 원기둥을 넣을 바구니 자리
CYL_NG = "basket_ng"            # 불량(다시 봐도 모름 포함) 원기둥을 놓을 자리
RELOOK_MAX = 1                  # 판정이 모름이면 한 바퀴 더 보는 횟수
VERDICT_WORD = {"ok": "정상", "ng": "불량", "unknown": "모름", None: "판정 없음"}


NO_SHAPE = ("카메라 줄에 모양 값이 없다. 셀이 색 찾기로 뜨지 않았다(블럭 찾기 camera-ros.py). "
            "셀을 detect:=color로 다시 띄운다")


def part_item(kind, entry, seen=None):
    """작업에 실어 보낼 부품 정보(셀이 순서 기록에 적는다). 색은 카메라가 본 색(seen)을 먼저 쓴다. 종류는 형태로
    고르니(parts_table.classify) 가르친 색과 다를 수 있고, arm1은 이 색으로 바구니를 고른다."""
    import parts_table
    seen = seen if seen is not None else entry.get("seen")
    color = seen if seen in parts_table.COLORS else entry.get("color")
    return {"kind": kind, "color": color, "look": entry.get("look"), "pick": entry.get("pick")}


def hold_count(state_text):
    """line/state 글에서 hold 중인 블럭 수. hold가 아니면 None. 팔 작업 대기 중이면 None."""
    if not state_text or not state_text.startswith("hold") or "팔 작업 대기" in state_text:
        return None
    try:
        return int(state_text.split()[1])
    except (IndexError, ValueError):
        return None


def sort_action(kind, entry, occupied, insp, poses, dest=CYL_BASKET):
    """구별한 부품 하나를 어떻게 할지. (할 일, 집는 자리, 놓는 자리, 말).
    할 일: "pick"(집어서 놓기), "roller"(롤러에 올리고 팔 치우기), "reverse"(라인이 뒤로 돌려 검사를 마치게),
    "empty"(롤러 원기둥을 dest로 먼저), "wait"(사람·판정을 기다림).
    dest는 검사를 마친 롤러 원기둥을 놓을 자리(판정 결과). None이면 아직 정하지 못했다(한 바퀴 더 보는 중)."""
    import cell_state
    for spot in (entry["pick"], entry["place"]):
        if spot not in poses:
            return "wait", None, None, "%s의 자리 '%s'가 저장돼 있지 않다. 먼저 가르친다" % (kind, spot)
    if entry["place"] != cell_state.ROLLER_SPOT:
        return "pick", entry["pick"], entry["place"], ""
    if not occupied:
        return "roller", entry["pick"], cell_state.ROLLER_SPOT, ""
    if not insp or not insp.get("active"):
        # 검사가 끝났는지 모르면 롤러 원기둥을 옮기지 않는다
        return "wait", None, None, ("롤러가 찼는데 라인의 검사 상태(line/inspect)를 모른다. 라인 설정의 roller_inspect를"
                                    " 보거나, 롤러 원기둥을 손으로 치우고 arm_cmd.py <팔> roller empty로 고친다")
    if not insp.get("done"):
        return "reverse", None, None, ("롤러 검사가 남아(%.0f/%.0f mm) 벨트를 뒤로 돌려 마친다. 원기둥은 다시 온다"
                                       % (insp.get("range_mm", 0.0), insp.get("need_mm", 0.0)))
    if dest is None:
        return "wait", None, None, "롤러 원기둥을 한 바퀴 더 보는 중이다"
    if dest in poses:
        return "empty", cell_state.ROLLER_SPOT, dest, "검사를 마친 롤러 원기둥을 %s로 먼저 옮긴다" % dest
    return "wait", None, None, ("롤러가 찼고 놓을 자리(%s)가 없다. 가르치거나, 롤러 원기둥을 손으로 치우고"
                                " arm_cmd.py <팔> roller empty로 고친다" % dest)


def idle_action(occupied, insp, poses, dest=CYL_BASKET):
    """부품이 서 있지 않을 때 할 일. 롤러 검사가 끝났으면 롤러 원기둥을 dest로 옮긴다. 할 일이 없으면 None."""
    import cell_state
    if occupied and insp and insp.get("active") and insp.get("done") and dest and dest in poses:
        return "empty", cell_state.ROLLER_SPOT, dest
    return None


def set_line_auto(publish, read_state, on, wait=3.0, clock=time.monotonic, sleep=time.sleep):
    """라인 자동을 켜거나(on) 끈다. line/state가 바뀔 때까지 0.3초마다 다시 보내고, wait초 안에 바뀌면 True.
    이미 그 상태면 보내지 않는다. 라인은 카메라 줄이 안 오면 자동을 켜지 않는다(line_controller_node.set_auto)."""
    def matches():
        state = read_state()
        if state is None:
            return False
        manual = state.startswith("manual")     # "manual (카메라 끊김)", "manual 검사 …"처럼 뒤에 붙는다
        return (not manual) if on else manual
    if matches():
        return True
    end = clock() + wait
    while True:
        publish(on)
        step_end = min(end, clock() + 0.3)
        while clock() < step_end:
            if matches():
                return True
            sleep(0.05)
        if matches():
            return True
        if clock() >= end:
            return False


PANEL_LINE = "line2"             # arm2가 패널을 놓는 벨트(poly_drop)
PANEL_BASKET = "basket_poly"    # line2 팔(arm1)이 정상(또는 판정하지 않은) 패널을 넣는 바구니
PANEL_NG = "basket_ng"          # 불량·모름 패널을 넣는 arm1 자리(panel_judge, 2026-12-16 Lee). 모름도 사람이 다시 보게 여기로
BASKET_STEP_MM = 20.0           # 바구니에 놓을 때마다 놓는 높이를 이만큼 올린다(패널이 쌓인다, 2026-12-16 Lee)
BASKET_SLOTS = 5                # 이만큼 놓은 뒤에는 처음 높이로 돌아간다(그 전에 바구니를 비운다)


def panel_pick(item, poses):
    """line2 팔이 순서 기록 한 줄(item)의 부품을 집을 자세. pick_<모양 종류>(parts_table.family), 없으면 arm2가 쓴 자세
    이름(item의 pick), 그것도 그 팔에 없으면 None."""
    import parts_table
    if not item:
        return None
    for name in ("pick_%s" % parts_table.family(item.get("kind") or ""), item.get("pick")):
        if name and name in poses:
            return name
    return None


class PanelLoop:
    """line2(arm1) 한 바퀴씩(step). 앞뒤 촬영을 마친 패널이 서면(hold) 순서 기록 맨 앞이 그 부품이라고 보고, 그 종류의
    집는 자세로 집어 바구니에 놓은 뒤 순서 기록에서 꺼낸다(2026-12-16 Lee: sort loop에 line2를 묶는다).
    judge(item)가 있으면 집기 전에 앞뒤 촬영 사진으로 판정해(panel_judge) 불량·모름은 ng_basket, 정상·판정 안 함은
    basket에 놓는다. judge가 None을 내면(사진 도구가 없어 판정할 수 없음) basket에 놓고 알린다.
    ROS·팔·파일은 넘겨받은 함수로만 만진다."""

    def __init__(self, read_state, queue_front, queue_pop, run_job, load_poses, arm_state,
                 say=print, sleep=time.sleep, clock=time.monotonic, basket=PANEL_BASKET,
                 step_mm=BASKET_STEP_MM, slots=BASKET_SLOTS, set_auto=None, judge=None, ng_basket=PANEL_NG):
        self.read_state, self.queue_front, self.queue_pop = read_state, queue_front, queue_pop
        self.run_job, self.load_poses, self.arm_state = run_job, load_poses, arm_state
        self.say, self.sleep, self.clock, self.basket = say, sleep, clock, basket
        self.step_mm, self.slots = float(step_mm), max(int(slots), 1)
        self.judge, self.ng_basket = judge, ng_basket
        self.skip_hold = None
        self.done_jobs = 0
        self.placed = {}            # 바구니마다 놓은 수. 놓는 높이 = step_mm × (placed % slots)
        self.counts = {"ok": 0, "ng": 0, "unknown": 0, "none": 0, None: 0}    # 판정 결과별로 옮긴 수
        # set_auto(on) → 켜졌는가. 있으면 벨트 2를 평소 세워 두고 패널이 넘어올 때만 돌린다(2026-12-16 Lee)
        self.set_auto = set_auto
        self.auto_retry_at = None
        self.busy = False           # arm1에 작업을 보내 기다리는 중(끝낼 때 stop을 보낼지)

    def wait_leave_hold(self, timeout=15.0):
        end = self.clock() + timeout
        while self.clock() < end:
            if not hold_count(self.read_state()):
                return
            self.sleep(0.2)

    def manage_auto(self, text):
        """벨트 2를 넘어온 패널(순서 기록)이 있을 때만 돌린다. 있는데 서 있으면 켜고, 다 집어 가 없고 세운 패널도
        없으면 끈다. 라인이 켜기를 거절하면(카메라 줄 없음) 5초 뒤 다시 해 본다."""
        if self.set_auto is None:
            return
        want = self.queue_front() is not None
        manual = text is None or text.startswith("manual")
        if want != manual:
            return                      # 이미 바라는 상태다
        if not want and hold_count(text):
            return                      # 순서 기록에 없는 패널이 서 있다(손으로 올림). 세우지 않는다
        now = self.clock()
        if self.auto_retry_at is not None and now < self.auto_retry_at:
            return
        self.auto_retry_at = now + 5.0
        ok = self.set_auto(want)
        if want:
            self.say("line2: 패널이 넘어와 벨트 2를 돌린다" if ok else
                     "주의: line2: 패널이 넘어왔는데 자동이 켜지지 않았다(지금 %s). 5초 뒤 다시 켜 본다" % (text or "상태 없음"))
        else:
            self.say("line2: 남은 패널이 없어 벨트 2를 세운다" if ok else "주의: line2: 자동을 끄지 못했다")

    def step(self):
        """한 번 보고 할 일을 한다. 계속하면 True, 멈춰야 하면 False."""
        st = self.arm_state()
        if st in ("Hold", "Alarm", "NoReply", "Disconnected"):
            self.say("line2 팔이 %s라 line2를 멈춘다. 팔 칸에서 풀고 다시 시작한다" % st)
            return False
        if st != "Idle":
            self.sleep(0.2)
            return True
        text = self.read_state()
        self.manage_auto(text)
        if not hold_count(text):
            self.skip_hold = None
            self.sleep(0.2)
            return True
        if text == self.skip_hold:
            self.sleep(0.3)
            return True
        item = self.queue_front()
        poses = self.load_poses()
        pick = panel_pick(item, poses)
        why = None
        if item is None:
            why = "선 패널이 순서 기록에 없어 무엇인지 모른다(python3 cell_state.py로 본다)"
        elif pick is None:
            why = "%s를 집는 자세가 line2 팔에 없다(pick_%s를 가르친다)" % (item.get("kind"), item.get("kind"))
        elif self.basket not in poses:
            why = "바구니 자리 %s가 line2 팔에 없다" % self.basket
        if why:
            self.say("line2: 집지 않는다: %s. 패널을 치우면 다음으로 간다" % why)
            self.skip_hold = text
            return True
        verdict, note = None, "판정 안 함"
        if self.judge is not None:
            res = self.judge(item)
            verdict, note = panel_verdict_text(res)
        dest = self.ng_basket if verdict in ("ng", "unknown") else self.basket
        if dest not in poses:
            self.say("line2: 집지 않는다: %s(%s)인데 놓을 자리 %s가 line2 팔에 없다. 가르치거나 패널을 치운다"
                     % (item.get("kind"), note, dest))
            self.skip_hold = text
            return True
        n = self.placed.get(dest, 0)
        slot = n % self.slots
        if slot == 0 and n:
            self.say("line2: %s에 %d개를 놓았다. 처음 높이로 돌아가니 바구니를 비운다(쌓인 패널을 누르지 않게)"
                     % (dest, self.slots))
        dz = self.step_mm * slot
        self.say("line2: %s(%s) %s → %s에서 집어 %s(+%.0f mm)에 놓는다"
                 % (item.get("kind"), item.get("color") or "-", note, pick, dest, dz))
        self.busy = True
        try:
            failed = self.run_job(pick, dest, item, dz) != 0
        finally:
            self.busy = False
        if failed:
            self.say("line2: %s 작업이 실패해 line2를 멈춘다. 팔과 부품을 보고 다시 시작한다" % item.get("kind"))
            return False
        self.queue_pop()
        self.done_jobs += 1
        self.placed[dest] = n + 1
        self.counts[verdict] = self.counts.get(verdict, 0) + 1
        self.wait_leave_hold()
        return True


def panel_verdict_text(res):
    """panel_judge 결과 → (판정 ok·ng·unknown·none 또는 None, 알릴 말). None은 판정할 수 없었다(사진 도구 없음)."""
    if res is None:
        return None, "판정 못 함(판정 기준·앞뒤 촬영·사진 도구 가운데 없는 것이 있다. 시작할 때 알림, line2.yaml sweep_inspect, 셀 inspect:=true를 본다)"
    v = res.get("verdict")
    if v not in ("ok", "ng", "unknown", "none"):
        return "unknown", "판정 오류(%s)" % res.get("why", v)
    score = "" if res.get("score") is None or res.get("thr") is None else \
        " %.3f/기준 %.3f" % (res["score"], res["thr"])
    seen = "" if res.get("compared") is None else ", %d장 견줌" % res["compared"]
    if v == "none":
        return v, "판정 안 함(%s)" % res.get("why", "")
    if v == "unknown":
        return v, "모름(%s) → 사람이 다시 본다" % res.get("why", "")
    return v, "%s(%s%s%s)" % ({"ok": "정상", "ng": "불량"}[v], res.get("shape"), score, seen)


class SortLoop:
    """sort loop 한 바퀴씩(step). ROS·팔·파일은 넘겨받은 함수로만 만져 시험에서 바꿔 끼운다."""

    def __init__(self, read_state, read_inspect, collect, classify, run_job, move, publish_reverse,
                 load_poses, roller_occupied, arm_state, say=print, sleep=time.sleep, clock=time.monotonic,
                 judge=None, read_photos=None, publish_reinspect=None):
        self.read_state, self.read_inspect, self.collect, self.classify = read_state, read_inspect, collect, classify
        self.run_job, self.move, self.publish_reverse = run_job, move, publish_reverse
        self.load_poses, self.roller_occupied, self.arm_state = load_poses, roller_occupied, arm_state
        self.say, self.sleep, self.clock = say, sleep, clock
        # 판정: judge(폴더, 종류) → cylinder_judge 결과 사전(실패하면 None). None이면 판정하지 않고 바구니로(예전 방식)
        self.judge, self.read_photos, self.publish_reinspect = judge, read_photos, publish_reinspect
        self.skip_hold = None       # 이 hold 글이 바뀔 때까지 다시 보지 않는다(모름·사람 기다림)
        self.done_jobs = 0
        self.verdict = None         # 롤러 원기둥 판정 {"run", "result", "dest"}
        self.relooks = 0            # 롤러 원기둥을 다시 본 횟수
        self.roller_entry = None    # 롤러에 올린 원기둥 종류의 표 줄(judge_type)
        self.counts = {"ok": 0, "ng": 0, "unknown": 0, None: 0}

    def roller_dest(self, occupied, insp, poses):
        """검사를 마친 롤러 원기둥을 놓을 자리. 검사 중이거나 한 바퀴 더 보는 중이면 None."""
        if not occupied:
            self.verdict, self.relooks = None, 0
            return None
        if not (insp and insp.get("active") and insp.get("done")):
            return None
        run = insp.get("run")
        if self.verdict is None or self.verdict["run"] != run:
            self.verdict = self.decide(run, poses)
        return self.verdict["dest"]

    def decide(self, run, poses):
        """검사를 마친 원기둥 사진을 판정해 놓을 자리를 정한다. 모름이면 한 바퀴 더 보게 하고 dest None."""
        if self.judge is None:
            return {"run": run, "result": None, "dest": CYL_BASKET}
        ph = self.read_photos() if self.read_photos else None
        # 첫 판정이 모름이라 다시 보는 중에 사진 도구가 끊겼다. 제대로 보지 않은 원기둥을 바구니로 보내지 않는다
        lost = ph is None and self.relooks > 0
        if ph is None and not lost:
            # 사진 도구가 없다(셀을 inspect:=true로 안 띄움). 라인도 벨트 거리로만 검사를 끝냈다. 예전처럼 바구니로
            self.say("주의: 검사 사진 도구(inspect_record.py)의 소식이 없어 판정 없이 %s로 옮긴다. 셀을 inspect:=true로"
                     " 띄웠는지 본다" % CYL_BASKET)
            self.counts[None] += 1
            return {"run": run, "result": None, "dest": CYL_BASKET}
        folder = None if lost else (ph.get("dir") if ph.get("run") == run else None)
        if lost:
            res = {"result": "unknown", "relook": False, "why": "다시 보는 중에 사진 도구(inspect_record.py) 소식이 끊겼다"}
        elif not folder:
            res = {"result": "unknown", "relook": True,
                   "why": "사진 도구는 있는데 이 검사(%s)의 사진이 한 장도 없다(카메라 화면이 안 옴)" % run}
        else:
            res = self.judge(folder, (self.roller_entry or {}).get("judge_type"))
            if not res:
                res = {"result": "unknown", "relook": True, "why": "판정하다 오류가 났다(위 줄)"}
        result = res.get("result")
        self.say("원기둥 판정: %s (점수 %s / 기준 %s, %s, %s장, 빈 각도 %s°)%s  %s" % (
            VERDICT_WORD.get(result, result), res.get("score"), res.get("threshold"), res.get("type"),
            res.get("frames"), res.get("max_gap_deg"), " — " + res["why"] if res.get("why") else "", folder or "-"))
        if result == "unknown":
            if res.get("relook") and self.relooks < RELOOK_MAX and self.publish_reinspect:
                self.relooks += 1
                self.say("판정이 모름이라 롤러 원기둥을 한 바퀴 더 본다(%d/%d)" % (self.relooks, RELOOK_MAX))
                self.publish_reinspect()
                return {"run": run, "result": result, "dest": None}
            if lost:
                self.say("사진 도구가 끊겨 다시 보지 못했다. %s로 둔다(셀을 inspect:=true로 다시 띄운다)" % CYL_NG)
            elif not res.get("relook"):
                self.say("다시 돌려도 같은 모름이라 바로 %s로 둔다. 화면 상태 bad면 모델이 지금 카메라·조명과 맞지 않는다:"
                         " 새 사진으로 다시 학습하거나 sort loop nojudge로 돌린다" % CYL_NG)
        dest = CYL_BASKET if result == "ok" else CYL_NG
        self.counts[result if result in self.counts else "unknown"] += 1
        if dest not in poses:
            self.say("주의: %s 원기둥을 놓을 자리(%s)가 저장돼 있지 않다. 가르치면 옮긴다(그때까지 롤러에 둔다)"
                     % (VERDICT_WORD.get(result, result), dest))
        return {"run": run, "result": result, "dest": dest}

    def wait_leave_hold(self, timeout=15.0):
        """방금 집어 간 부품을 다시 보지 않게, 라인이 그 hold에서 나올 때까지 기다린다."""
        end = self.clock() + timeout
        while self.clock() < end:
            n = hold_count(self.read_state())
            if not n:
                return
            self.sleep(0.2)

    def step(self):
        """한 번 보고 할 일을 한다. 계속하면 True, 멈춰야 하면 False."""
        st = self.arm_state()
        if st in ("Hold", "Alarm", "NoReply", "Disconnected"):
            self.say("팔이 %s라 멈춘다. 팔 칸에서 풀고 다시 시작한다" % st)
            return False
        if st != "Idle":
            self.sleep(0.2)
            return True
        text = self.read_state()
        n = hold_count(text)
        poses = self.load_poses()
        occupied = self.roller_occupied()
        insp = self.read_inspect()
        dest = self.roller_dest(occupied, insp, poses)
        if not n:
            self.skip_hold = None
            act = idle_action(occupied, insp, poses, dest)
            if act:
                if not self.empty_roller(act[2]):
                    return False
            else:
                self.sleep(0.2)
            return True
        if text == self.skip_hold:
            self.sleep(0.3)
            return True
        kind, entry, why = self.classify(self.collect())
        if kind is None:
            self.say("집지 않는다: %s. 부품을 치우면 다음으로 간다" % why)
            self.skip_hold = text
            return True
        act, pick, place, note = sort_action(kind, entry, occupied, insp, poses, dest)
        if note:
            self.say(note)
        if act == "wait":
            self.skip_hold = text
            return True
        if act == "reverse":
            self.publish_reverse()
            self.wait_leave_hold(timeout=5.0)
            return True
        if act == "empty":
            if not self.empty_roller(place):
                return False
            return True                 # 다음 step에서 기다리던 원기둥을 롤러에 올린다
        self.say("%s → %s에서 집어 %s에 놓는다" % (kind, pick, place))
        if self.run_job(pick, place, part_item(kind, entry)) != 0:
            self.say("%s 작업이 실패해 멈춘다. 팔과 부품을 보고 다시 시작한다" % kind)
            return False
        self.done_jobs += 1
        if act == "roller":
            self.roller_entry = entry
            if PARK_SPOT in poses:
                if self.move(PARK_SPOT) != 0:
                    self.say("팔을 %s로 치우지 못해 멈춘다" % PARK_SPOT)
                    return False
            else:
                self.say("주의: 팔을 치울 자리(%s)가 없어 팔이 롤러 위에 남는다. 검사 사진이 가려진다" % PARK_SPOT)
        self.wait_leave_hold()
        return True


    def empty_roller(self, dest):
        """검사를 마친 롤러 원기둥을 판정에 따라 dest로 옮긴다. 실패하면 False."""
        import cell_state
        result = (self.verdict or {}).get("result")
        self.say("롤러 원기둥(%s)을 %s로 옮긴다" % (VERDICT_WORD.get(result, result), dest))
        if self.run_job(cell_state.ROLLER_SPOT, dest, {"kind": "cylinder", "verdict": result}) != 0:
            self.say("롤러 원기둥을 %s로 옮기지 못해 멈춘다" % dest)
            return False
        self.done_jobs += 1
        self.verdict, self.relooks, self.roller_entry = None, 0, None
        return True

    def summary(self):
        c = self.counts
        return "옮긴 작업 %d개, 원기둥 판정 정상 %d·불량 %d·모름 %d·판정 없음 %d" % (
            self.done_jobs, c["ok"], c["ng"], c["unknown"], c[None])


def panel_summary(panel):
    if panel is None:
        return ""
    c = panel.counts
    return ", line2 옮긴 패널 %d개(정상 %d, 불량 %d, 모름 %d, 판정 안 함 %d)" % (
        panel.done_jobs, c.get("ok", 0), c.get("ng", 0), c.get("unknown", 0), c.get("none", 0) + c.get(None, 0))


def start_panel_loop(args, cfg, link, arms, panel_line, panel_arm_name):
    """line2 팔(arm1)의 PanelLoop를 뒤 스레드로 띄운다. (PanelLoop 또는 None, 끝낼 때 부를 함수).
    노드가 없으면 line2 없이 간다. 끝낼 때는 멈추라고 알리고, 작업 중이면 그 팔에 stop을 보내고, line2 자동을
    시작 전대로 되돌린다."""
    import json
    import threading
    import arm_teleop
    import cell_state
    import mirobot
    from std_msgs.msg import Bool, String
    nothing = (None, lambda: None)
    if not panel_arm_name:
        return nothing
    arm1 = arms.get(panel_arm_name)
    if arm1 is None or not arm_teleop.wait_for_node(arm1):
        print("line2: %s 컨트롤러 노드가 없어 line2는 돌리지 않는다(line1만 돈다)" % panel_arm_name)
        return nothing
    ns = (panel_line.get("namespace") or "").strip("/")
    topic = (lambda t: "/%s/%s" % (ns, t)) if ns else (lambda t: "/" + t)
    st = {"state": None, "insp": None, "photos": None, "photos_at": 0.0}
    link.node.create_subscription(String, topic("line/state"), lambda m: st.__setitem__("state", m.data), 10)
    auto_pub = link.node.create_publisher(Bool, topic("line/auto"), 10)

    def on_insp(m):
        st["insp"] = json.loads(m.data)

    def on_photos(m):
        st["photos"], st["photos_at"] = json.loads(m.data), time.monotonic()
    link.node.create_subscription(String, topic("line/inspect"), on_insp, 10)
    link.node.create_subscription(String, topic("line/inspect_photos"), on_photos, 10)
    use_judge = "nojudge" not in args.words[2:]
    judger = {"j": None}            # 뒤 스레드가 정상품 사진을 다 읽으면 채운다(약 15초)

    def judge(item):
        """서 있는 패널(item)을 이 패널의 앞뒤 촬영 사진으로 판정한다. 판정할 수 없으면(기준 파일·앞뒤 촬영·사진 도구가
        없음) None. 원기둥처럼 판정을 아예 쓸 수 없을 때만 예전처럼 basket_poly로 간다."""
        import panel_judge
        if judger["j"] is None:
            return None
        insp = st["insp"]
        if not insp or insp.get("kind") != "sweep":
            return None                 # 앞뒤 촬영을 하지 않는다(line2.yaml sweep_inspect). 판정할 수 없다
        if not insp.get("done"):
            return {"verdict": "unknown", "why": "이 패널의 앞뒤 촬영이 끝나지 않았다(촬영 %s)" % insp.get("run")}
        end = time.monotonic() + 3.0
        while True:                 # 사진 도구가 이 촬영(run)의 폴더를 닫을 때까지 조금 기다린다
            ph = st["photos"]
            fresh = ph is not None and time.monotonic() - st["photos_at"] <= 3.0
            if fresh and ph.get("run") == insp.get("run") and not ph.get("open") and ph.get("dir"):
                break
            if time.monotonic() > end:
                if not fresh:
                    return None
                return {"verdict": "unknown", "why": "이 촬영(%s)의 사진이 없다(사진 도구의 마지막 촬영 %s)"
                        % (insp.get("run"), ph.get("run"))}
            time.sleep(0.1)
        try:
            return judger["j"].judge_dir(ph["dir"], panel_judge.shape_of(item.get("kind")))
        except Exception as exc:
            return {"verdict": "unknown", "why": "판정 오류 %s %s" % (type(exc).__name__, exc)}
    args1 = copy.copy(args)
    args1.arm = panel_arm_name
    def poses():
        return arm_teleop.load_poses().get(panel_arm_name, {})
    if PANEL_BASKET not in poses():
        print("주의: line2: 바구니 자리 %s가 %s에 없다. 가르치기 전까지 line2 패널은 집지 않는다" % (PANEL_BASKET, panel_arm_name))

    def arm_state():
        s = arm1.status()
        return s["state"] if s else "NoReply"
    panel = PanelLoop(lambda: st["state"], lambda: (cell_state.queue_items(PANEL_LINE) or [None])[0],
                      lambda: cell_state.queue_pop(PANEL_LINE),
                      lambda pick, place, item, dz: run_pick_place(args1, cfg, link, arm1, pick, place, confirm=False,
                                                                   item=item, place_dz=dz),
                      poses, arm_state, say=lambda m: print(m, flush=True),
                      step_mm=mirobot.arm_setting(cfg, panel_arm_name, "basket_step_mm", BASKET_STEP_MM),
                      slots=mirobot.arm_setting(cfg, panel_arm_name, "basket_slots", BASKET_SLOTS),
                      set_auto=lambda on: set_line_auto(lambda v: auto_pub.publish(Bool(data=v)), lambda: st["state"], on),
                      judge=judge if use_judge else None)
    end = time.monotonic() + 2.0
    while st["state"] is None and time.monotonic() < end:
        time.sleep(0.05)
    print("line2: 벨트 2는 서 있다가 arm2가 패널을 넘기면(순서 기록) 돌고, %s가 집어 넣은 뒤 남은 패널이 없으면 선다"
          % panel_arm_name)
    if use_judge:
        print("line2 판정: 앞뒤 촬영 사진의 하얀 반사로 판정해 정상·판정 안 함 → %s, 불량·모름 → %s" % (PANEL_BASKET, PANEL_NG))
        if PANEL_NG not in poses():
            print("주의: line2: 불량 자리 %s가 %s에 없다. 불량·모름 패널은 집지 않고 기다린다" % (PANEL_NG, panel_arm_name))
    else:
        print("line2 판정: 하지 않는다(nojudge). 패널은 모두 %s로" % PANEL_BASKET)
    stop = threading.Event()

    def load_judge():
        try:
            import panel_judge
            j = panel_judge.Judge()
            path, made = j.load(log=lambda m: print("line2: " + m, flush=True))
            judger["j"] = j
            print("line2 판정 준비: %s (만든 때 %s). U처럼 기준값이 없는 모양은 판정하지 않는다" % (path, made), flush=True)
        except Exception as exc:
            print("주의: line2 판정 기준을 읽지 못했다: %s %s. 패널은 판정 없이 %s에 놓는다"
                  " (python3 panel_judge.py build로 만든다)" % (type(exc).__name__, exc, PANEL_BASKET), flush=True)

    def run():
        try:
            if use_judge:
                load_judge()
            while not stop.is_set() and panel.step():
                pass
            if not stop.is_set():
                print("line2가 멈췄다(옮긴 패널 %d개). line1은 계속 돈다" % panel.done_jobs, flush=True)
        except Exception as exc:
            print("line2가 오류로 멈췄다: %s %s. line1은 계속 돈다" % (type(exc).__name__, exc), flush=True)
    thread = threading.Thread(target=run, name="line2-loop", daemon=True)
    thread.start()

    def back():
        stop.set()
        if panel.busy:
            arm1.send({"op": "stop"})
            print("line2: %s에 stop을 보냈다. 이미 보낸 한 이동은 끝까지 간다" % panel_arm_name)
        thread.join(timeout=3.0)
        if not (st["state"] or "manual").startswith("manual"):
            ok = set_line_auto(lambda on: auto_pub.publish(Bool(data=on)), lambda: st["state"], False)
            print("line2 자동: %s" % ("껐다(벨트 2 정지)" if ok else "끄지 못했다. line2 벨트 칸에서 a로 끈다"))
    return panel, back


def cmd_sort_loop(args, cfg):
    """sort loop: 처음 한 번만 확인받고, 라인이 부품을 세울 때마다 구별해서 옮긴다. Ctrl+C로 끝낸다."""
    import json as _json
    import arm_teleop
    import cell_state
    import devices
    import mirobot
    import parts_table
    import part_shapes
    from arm_ros import open_ros_arms
    from std_msgs.msg import Bool, String
    if not sys.stdin.isatty():
        print("터미널이 아니라서 시작하지 않는다. 처음 한 번은 사람이 y로 확인해야 한다")
        return 1
    line_name, line = devices.line_for_controller(cfg["arms"][args.arm].get("controller"))
    if line is None:
        print("%s의 컨트롤러를 쓰는 라인이 없다" % args.arm)
        return 1
    ns = (line.get("namespace") or "").strip("/")
    topic = (lambda t: "/%s/%s" % (ns, t)) if ns else (lambda t: "/" + t)
    table = parts_table.load()
    poses = arm_teleop.load_poses().get(args.arm, {})
    if not table.get("parts"):
        print("가르친 종류가 없다(arm_cmd.py <팔> learn <종류>)")
        return 1
    # line2(arm1)도 같이 돌린다(2026-12-16 Lee). noline2면 이 팔의 라인만
    panel_line, panel_arm_name = None, None
    if "noline2" not in args.words[2:] and line_name != PANEL_LINE:
        try:
            panel_line = devices.line(PANEL_LINE)
            panel_arm_name = mirobot.arm_for_controller(cfg, panel_line.get("controller"))
        except Exception as exc:
            print("line2: 설정을 읽지 못해 line2는 돌리지 않는다: %s" % exc)
    link, arms = open_ros_arms(cfg, only=None if panel_arm_name else args.arm, signals=False)
    try:
        arm = arms[args.arm]
        if not arm_teleop.wait_for_node(arm):
            print("컨트롤러 노드가 없다. cell.sh로 띄웠는지 본다")
            return 1
        latest = {"state": None, "inspect": None}
        link.node.create_subscription(String, topic("line/state"), lambda m: latest.__setitem__("state", m.data), 10)
        link.node.create_subscription(String, topic("line/inspect"),
                                      lambda m: latest.__setitem__("inspect", _json.loads(m.data)), 10)
        reverse_pub = link.node.create_publisher(Bool, topic("line/reverse"), 10)
        latest["photos"], latest["photos_at"] = None, 0.0
        lcfg = line_params(line_name)
        photo_fresh = float(lcfg.get("photo_fresh_sec", 3.0))

        def on_photos(m):
            latest["photos"], latest["photos_at"] = _json.loads(m.data), time.monotonic()

        def read_photos():
            """사진 도구의 마지막 상태. photo_fresh_sec 넘게 소식이 없으면 None(사진 도구가 없다)."""
            if latest["photos"] is None or time.monotonic() - latest["photos_at"] > photo_fresh:
                return None
            return latest["photos"]
        link.node.create_subscription(String, topic("line/inspect_photos"), on_photos, 10)
        reinspect_pub = link.node.create_publisher(Bool, topic("line/reinspect"), 10)
        reader = ShapeReader(link, ns)
        judge = None
        if "nojudge" in args.words[2:]:
            print("원기둥 판정: 하지 않는다(nojudge). 검사를 마친 원기둥은 모두 %s로" % CYL_BASKET)
        else:
            try:
                import cylinder_judge
                judger = cylinder_judge.Judge(
                    max_gap=float(lcfg.get("photo_max_gap_deg", cylinder_judge.MAX_GAP_DEG)),
                    rev_mm=lcfg.get("rev_mm"))                     # 라인과 같은 한 바퀴 거리
                model_path, made = judger.load()
                print("원기둥 판정: %s (만든 때 %s). 정상 → %s, 불량 → %s, 모름 → 한 바퀴 더"
                      % (model_path, made, CYL_BASKET, CYL_NG))

                def judge(folder, type_=None):
                    try:
                        return judger.judge_dir(folder, type_)
                    except (Exception, SystemExit) as e:          # 사진 폴더가 비었거나 판정이 깨져도 loop는 잇는다
                        print("원기둥 판정이 실패했다(%s): %s" % (folder, e))
                        return None
            except (Exception, SystemExit) as e:
                print("주의: 원기둥 판정을 쓸 수 없다(%s). 검사를 마친 원기둥은 모두 %s로 옮긴다" % (e, CYL_BASKET))

        def collect():
            reader.q.clear()
            reader.lines = 0
            got, _many = reader.collect(10, 5.0)
            return got

        def classify(got):
            if not reader.lines:
                return None, None, CAMERA_SILENT
            if len(got) < 5:
                return None, None, "부품 하나를 %d장밖에 못 봤다(둘 이상이 보이거나 팔이 가림)" % len(got)
            tab = parts_table.load()
            name = majority([g[0] for g in got])
            shape = {k: m for k, (m, _sd) in part_shapes.summarize([g[3] for g in got]).items()}
            if not shape:
                return None, None, NO_SHAPE
            kind, why, ranked = parts_table.classify(tab, name, shape)
            print("구별: 카메라 이름 %s, 가까운 종류 %s" % (name, ", ".join("%s %.1f" % (k, d) for d, k in ranked[:3]) or "-"))
            # 본 색을 실어 보낸다(형태로 고른 종류의 가르친 색과 다를 수 있다, part_item)
            return kind, (dict(tab["parts"][kind], seen=name) if kind else None), why

        def run_job(pick, place, item):
            return run_pick_place(args, cfg, link, arm, pick, place, confirm=False, item=item)

        def move(name):
            done = wait_done_or_stop(arm, arm.send({"op": "move", "name": name}), DONE_WAIT_SEC)
            return 0 if isinstance(done, dict) and done.get("ok") else 1

        def arm_state():
            st = arm.status()
            return st["state"] if st else "NoReply"

        print("부품 표: " + ", ".join("%s(%s)" % (k, e.get("look") or e.get("color") or "-")
                                    for k, e in sorted(table["parts"].items())))
        print(cell_state.describe(cell_state.load()))
        for spot, why in ((PARK_SPOT, "롤러에 올린 뒤 팔을 치울 자리"), (CYL_BASKET, "정상 원기둥을 넣을 바구니"),
                          (CYL_NG, "불량(다시 봐도 모름) 원기둥을 놓을 자리")):
            print("%s %s: %s" % ("있음" if spot in poses else "없음", spot, why))
        print("y를 누르면 라인(%s) 자동을 켜(벨트가 돈다) 부품이 설 때마다 구별해서 옮긴다. Ctrl+C로 끝낸다" % line_name)
        if input("시작할까? y를 누르면 그다음부터는 묻지 않고 팔·벨트가 움직인다 [y/N] ").strip().lower() != "y":
            print("취소")
            return 1
        auto_pub = link.node.create_publisher(Bool, topic("line/auto"), 10)
        end = time.monotonic() + 2.0
        while latest["state"] is None and time.monotonic() < end:     # 라인 상태는 1초마다 온다
            time.sleep(0.05)
        was_manual = latest["state"] is None or latest["state"].startswith("manual")
        if set_line_auto(lambda on: auto_pub.publish(Bool(data=on)), lambda: latest["state"], True):
            print("라인 자동: %s" % ("켰다" if was_manual else "이미 켜져 있었다"))
        else:
            print("주의: 라인 자동이 켜지지 않았다(지금 %s). 카메라 줄이 안 오면 라인이 켜지 않는다. 런치 로그를 보고 "
                  "벨트 칸에서 a로 켠다. sort loop는 기다린다" % (latest["state"] or "라인 상태 없음"))

        panel, panel_back = start_panel_loop(args, cfg, link, arms, panel_line, panel_arm_name)

        def auto_back():
            # 시작 전에 꺼져 있었으면 끝낼 때 다시 꺼 벨트를 세운다(팔이 멈췄는데 벨트가 부품을 계속 가져오지 않게)
            panel_back()
            if was_manual:
                ok = set_line_auto(lambda on: auto_pub.publish(Bool(data=on)), lambda: latest["state"], False)
                print("라인 자동: %s" % ("껐다(벨트 정지)" if ok else "끄지 못했다. 벨트 칸에서 a로 끈다"))
        loop = SortLoop(lambda: latest["state"], lambda: latest["inspect"], collect, classify, run_job, move,
                        lambda: reverse_pub.publish(Bool(data=True)),
                        lambda: arm_teleop.load_poses().get(args.arm, {}),
                        lambda: cell_state.load()["roller_occupied"], arm_state,
                        judge=judge, read_photos=read_photos,
                        publish_reinspect=lambda: reinspect_pub.publish(Bool(data=True)))
        try:
            while loop.step():
                pass
        except KeyboardInterrupt:
            print("\nsort loop를 끝낸다(%s%s)" % (loop.summary(), panel_summary(panel)))
            auto_back()
            return 0
        print("sort loop가 멈췄다(%s%s)" % (loop.summary(), panel_summary(panel)))
        auto_back()
        return 1
    finally:
        link.close()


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
    import arm_teleop
    from arm_ros import open_ros_arms
    if len(args.words) != 4 or args.words[2] != "place":
        print("쓰는 법: arm_cmd.py <팔> pick <자리|블럭|물건> place <자리>")
        return 1
    target, place = args.words[1], args.words[3]
    if place not in arm_teleop.load_poses().get(args.arm, {}):
        print("놓을 자리 '%s'가 %s에 없다" % (place, args.arm))
        return 1
    if not sys.stdin.isatty():
        print("터미널이 아니라서 보내지 않는다. 사람이 y로 확인해야 한다")
        return 1
    # rclpy의 Ctrl+C 처리기를 깔지 않는다. 깔면 Ctrl+C에 ROS가 닫혀 stop을 보낼 수 없다.
    link, arms = open_ros_arms(cfg, only=args.arm, signals=False)
    try:
        arm = arms[args.arm]
        if not arm_teleop.wait_for_node(arm):
            print("컨트롤러 노드가 없다. cell.sh로 띄웠는지 본다")
            return 1
        return run_pick_place(args, cfg, link, arm, target, place, item=getattr(args, "item", None))
    finally:
        link.close()


def run_pick_place(args, cfg, link, arm, target, place, confirm=True, item=None, place_dz=0.0):
    """열린 ROS 연결(link, arm)로 집어서 놓기 하나를 한다. confirm이면 확인 화면에서 y를 받고, 아니면 바로 보낸다
    (sort loop가 처음 한 번만 확인받고 부른다). item(종류·색·생김새)은 작업에 실어 보내 셀이 순서 기록에 적는다.
    성공 0, 아니면 1."""
    import arm_calib
    import arm_teleop
    import devices
    import mirobot
    from arm_ros import RosBlocks
    poses = arm_teleop.load_poses().get(args.arm, {})
    if place not in poses:
        print("놓을 자리 '%s'가 %s에 없다" % (place, args.arm))
        return 1
    line_name, line = devices.line_for_controller(cfg["arms"][args.arm].get("controller"))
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
    if place_dz:
        cmd["place"]["dz"] = float(place_dz)        # 저장한 자리보다 높여 놓는다(바구니에 쌓기)
    if item:
        cmd["item"] = dict(item)
    import cell_state
    occupied = cell_state.load()["roller_occupied"]
    why, after = cell_state.roller_rule(cmd, occupied)
    if why:
        print(why)
        return 1
    print(describe(cmd, args.arm, block_name, poses))
    if after is not None:
        print("롤러 위 원기둥: %s → 성공하면 %s" % ("있음" if occupied else "없음", "있음" if after else "없음"))
    if confirm and input("보낼까? y를 누르면 팔이 움직인다 [y/N] ").strip().lower() != "y":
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
