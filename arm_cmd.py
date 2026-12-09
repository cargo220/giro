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

DONE_WAIT_SEC = 60.0        # 작업이 끝났다는 done을 기다리는 최대 시간
STABLE_WAIT_SEC = 2.0       # 블럭이 안정되길 기다리는 최대 시간
STOP_ACK_SEC = 1.0          # stop을 보낸 뒤 노드가 받았다는 done을 기다리는 시간
MOVED_PX = 3.0              # y를 받은 뒤 블럭이 이만큼(px) 넘게 움직였으면 보내지 않는다
BLOCK_WORDS = ("블럭", "물건")
STOP_SENT = object()        # wait_done_or_stop이 Ctrl+C로 stop을 보냈다는 표시


def pick_spec(arg, poses, blocks, calib, pick_z, camera_line):
    """pick에 넣을 사전. 저장한 자리 이름이면 {"name"}, 블럭·물건이면 보정으로 바꾼 좌표다. 거절은 ValueError(이유)."""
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
    x, y = arm_calib.pixel_to_arm(calib, u, v)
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


def _spot(name, poses):
    """저장한 자리 이름 뒤에 좌표·높이와 벨트 표시를 붙인다. poses에 없으면 이름만이다."""
    rec = (poses or {}).get(name)
    if not rec:
        return name
    p = rec["pose"]
    extra = ", 벨트 %s" % rec["belt"] if rec.get("belt") else ""
    return "%s(X %.1f Y %.1f Z %.1f%s)" % (name, p["x"], p["y"], p["z"], extra)


def describe(cmd, arm="", block="", poses=None):
    """확인 화면 한 줄. block은 카메라가 잡은 블럭 이름, poses는 그 팔의 저장한 자리 사전이다."""
    pick, place = cmd["pick"], cmd["place"]["name"]
    if "name" in pick:
        what = "%s 자리에서" % _spot(pick["name"], poses)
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
    ap.add_argument("words", nargs="+", help="pick <자리|블럭|물건> place <자리> | pick-z | tag <자리> <라인|none>")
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
        try:
            pick = pick_spec(target, poses, blocks, calib, pick_z, line_name)
        except ValueError as e:
            print(e)
            return 1
        if args.part and "name" not in pick:
            pick["part"] = args.part
        cmd = {"op": "pick_place", "pick": pick, "place": {"name": place}}
        print(describe(cmd, args.arm, block_name, poses))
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
    print("모르는 명령 '%s'. pick, pick-z, tag 중 하나다" % verb)
    return 1


if __name__ == "__main__":
    sys.exit(main())
