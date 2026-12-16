"""팔 명령(/armN/cmd의 JSON)을 단계 목록으로 바꾸고 높이·보정 범위를 검사한다.

ROS도 시리얼도 쓰지 않는 순수 계산이다. 단계를 실제로 보내는 일은 cell_node가 한다.
단계 형식:
  ("hold", line)                    다른 컨트롤러의 벨트 잡기
  ("move", pose, feed)              절대 직선 이동(x y z a b c)
  ("jog", dx, dy, dz, dc, feed)     상대 이동
  ("jog_joint", joint, deg, feed)   관절 하나 상대 회전
  ("pump", "on" | "off" | "blow")
  ("sleep", sec)
  ("home",), ("resume",)
  ("note", text)                    보내는 것 없이, 작업이 성공하면 done의 reason으로 알릴 말
"""
import math

import arm_calib
import mirobot as mb

DEFAULT_JOINT_FEED = 600
BLOW_SEC = 0.5              # 불어서 놓는 시간. 고정 값이다(설정의 grip_wait_sec와 따로)
FOREIGN_MOVE_NOTE = "남의 벨트 위 자리라 안전 높이에서 멈춘다"


class JobRejected(Exception):
    """str(exc)가 사람이 읽을 거절 이유다."""


def settings(cfg, arm):
    """그 팔의 높이·속도 설정. 팔 칸 → 맨 위 → 처음 값 차례다."""
    def get(key, default=None):
        return mb.arm_setting(cfg, arm, key, default)
    return {
        "safe_z_mm": get("safe_z_mm"),
        "z_min_mm": get("z_min_mm"),
        "feed_mm_min": get("feed_mm_min", 2000),
        "approach_mm": get("approach_mm", 20.0),
        "slow_feed_mm_min": get("slow_feed_mm_min", 600),
        "grip_wait_sec": get("grip_wait_sec", 0.5),
        "pick_z_mm": get("pick_z_mm"),          # 숫자이거나 부품 이름별 사전. 풀지 않는다
        # 집은 뒤 들고 옮기는 높이. 없으면 안전 높이로 올라가 옮기고, 있으면 집는 높이·놓는 높이 가운데 높은 쪽
        # + 이 값(mm)까지만 들어 옆으로 옮긴다(2026-12-10 arm2: 원기둥을 20 mm만 들어 바로 롤러로).
        "carry_mm": get("carry_mm"),
        # 들고 옮기는 높이의 바닥(mm). 무엇을 들든 이 높이 아래로는 옆으로 옮기지 않는다. 2026-12-15 arm2: 패널을
        # 50 + carry만큼만 들어 옮기다 롤러 위 원기둥(위 약 86)에 닿았다. travel_max_mm보다 높으면 받지 않는다.
        "carry_z_mm": get("carry_z_mm"),
        # 옆으로 옮기는 높이의 상한(mm). 위 조명을 낮춰 높이 옮기면 닿는다(2026-12-14). 없으면 상한 없음.
        "travel_max_mm": get("travel_max_mm"),
        "joint_feed_deg_min": get("joint_feed_deg_min", DEFAULT_JOINT_FEED),
    }


def _ready(status, allow_alarm=False):
    """보내도 되면 None, 아니면 거절 이유 (arm_teleop.Teleop.ready()와 같은 말)."""
    if status is None:
        return "팔이 답하지 않는다"
    state = status["state"]
    if state == "Alarm" and not allow_alarm:
        return "Alarm이다. 팔 주변을 비우고 h → y로 원점 복귀부터 한다"
    if state == "Hold":
        return ("Hold(일시 정지)다. 이때 보낸 명령은 쌓였다가 풀리는 순간 실행되니 보내지 않는다."
                " u로 일시 정지를 푼다(쌓인 명령이 실행된다)")
    if state in mb.BLOCKED and not (allow_alarm and state == "Alarm"):
        return "%s 중이라 받지 않는다" % state
    return None


def _num(value, name):
    """명령에서 온 숫자. NaN·Infinity나 숫자가 아닌 값은 ValueError(→ 명령 형식 거절)다."""
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError("%s은(는) 유한한 숫자여야 한다(받은 값 %r)" % (name, value))
    return float(value)


def _need(s, key, label, hint=None):
    if s.get(key) is None:
        raise JobRejected("%s이(가) 없다. config/arms.json의 %s" % (label, hint or key))
    return s[key]


def _check_z(s, z, what):
    z_min = _need(s, "z_min_mm", "Z 하한")
    if z < z_min:
        raise JobRejected("%s의 Z %.1f mm가 하한 %.1f mm 아래다" % (what, z, z_min))


def _full_pose(x, y, z, c):
    return {"x": x, "y": y, "z": z, "a": 0.0, "b": 0.0, "c": c}


def _lift(now, z):
    """지금 자리에서 z로 곧게 오르는 목표. A B C는 지금 값을 둔다(오르면서 컵 방향을 바꾸지 않는다)."""
    return {"x": now["x"], "y": now["y"], "z": z, "a": now["a"], "b": now["b"], "c": now["c"]}


def _saved(poses, name, missing):
    """저장한 자리를 (pose, belt)로 푼다. x y z a b c가 다 유한한 숫자여야 한다.
    없는 이름이면 missing을 이유로 거절한다."""
    saved = poses.get(name)
    if saved is None:
        raise JobRejected(missing)
    pose = saved.get("pose") if isinstance(saved, dict) else None
    out = {}
    for k in ("x", "y", "z", "a", "b", "c"):
        v = pose.get(k) if isinstance(pose, dict) else None
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            raise JobRejected("저장한 자리 %s에 %s이 없다" % (name, k))
        out[k] = float(v)
    return out, saved.get("belt")


# 저장한 자리를 옮겨 잡는 최대 거리(mm). 카메라가 본 부품이 기준 자리에서 조금 비켜 있을 때만 쓴다.
MAX_OFFSET_MM = 10.0
MAX_RAISE_MM = 150.0           # 저장한 자리를 높여 놓는 최대 높이(dz, 바구니에 쌓기)


def _spot(spec, status, s, poses, calib, label):
    """pick·place 한 곳을 (pose, belt)로 푼다. 좌표는 보정 범위 안이어야 한다.
    저장한 자리에 "offset": {"x", "y"}(mm)가 있으면 그만큼 옮긴 자리다(MAX_OFFSET_MM 안, 높이·A B C는 그대로).
    "dz"(mm)가 있으면 그만큼 높인 자리다(0~MAX_RAISE_MM)."""
    if "name" in spec:
        pose, belt = _saved(poses, spec["name"], "%s 자리 '%s'가 저장돼 있지 않다" % (label, spec["name"]))
        off = spec.get("offset")
        if off is not None:
            if not isinstance(off, dict):
                raise ValueError("%s offset은 {\"x\", \"y\"} 사전이어야 한다" % label)
            dx, dy = _num(off.get("x"), "%s offset x" % label), _num(off.get("y"), "%s offset y" % label)
            if math.hypot(dx, dy) > MAX_OFFSET_MM:
                raise JobRejected("%s 자리 '%s'를 %.1f mm 옮겨 잡으라 했다. %.0f mm보다 멀면 옮겨 잡지 않는다"
                                  % (label, spec["name"], math.hypot(dx, dy), MAX_OFFSET_MM))
            pose = dict(pose, x=pose["x"] + dx, y=pose["y"] + dy)
        dz = spec.get("dz")
        if dz is not None:
            # 저장한 자리보다 dz(mm)만큼 높은 곳. 바구니에 패널을 쌓을 때 놓을 때마다 높인다(2026-12-16 arm1)
            dz = _num(dz, "%s dz" % label)
            if not 0.0 <= dz <= MAX_RAISE_MM:
                raise JobRejected("%s 자리 '%s'를 %.1f mm 높이라 했다. 0~%.0f mm만 받는다" % (label, spec["name"], dz, MAX_RAISE_MM))
            pose = dict(pose, z=pose["z"] + dz)
        return pose, belt if belt is not None else spec.get("belt")
    x, y, z = (_num(spec[k], "%s %s" % (label, k)) for k in ("x", "y", "z"))
    if calib is None:
        raise JobRejected("%s 좌표를 쓰려면 이 팔의 보정 파일이 있어야 한다(보정 없음)" % label)
    if not arm_calib.trusted(calib, x, y):
        raise JobRejected("%s 좌표 (%.1f, %.1f)가 보정 범위 밖이다" % (label, x, y))
    return _full_pose(x, y, z, status["pose"]["c"]), spec.get("belt")


def _holds(belts, own_line):
    out = []
    for belt in belts:
        if belt and belt != own_line and ("hold", belt) not in out:
            out.append(("hold", belt))
    return out


def travel_height(s, now_z, target_z):
    """옆으로 옮기는 높이. 안전 높이, 목표 높이 + 접근(approach_mm), 지금 높이 + 접근 가운데 가장 높은 것이다.
    - 떠나는 자리에서도 접근만큼 곧게 든다. 2026-12-14: pick_cyl에서 1 mm만 들고 옆으로 가 컵이 원기둥을 끌어 돌렸다.
    - travel_max_mm(위 조명 아래 높이)을 넘지 않는다. 원점처럼 그보다 높은 데서 출발하면 제자리에서 그 높이로 곧게
      내려온다(원점 아래는 조명 아래 높이까지 비어 있다고 본다). 다만 안전 높이·목표 + 접근보다 낮게는 깎지 않는다."""
    base = max(s["safe_z_mm"], target_z + s["approach_mm"])
    want = max(base, now_z + s["approach_mm"])
    cap = s.get("travel_max_mm")
    if cap is not None:
        try:
            cap = _num(cap, "travel_max_mm")
        except ValueError:
            raise JobRejected("config/arms.json의 travel_max_mm이 숫자가 아니다: %r" % (cap,))
        want = min(want, max(cap, base))
    return want


def _lift_over(status, s, pose, feed):
    """지금 XY에서 옮기는 높이(travel_height)로 곧게 오르거나 내림 → 그 높이 그대로 목표 XY 위로 → 목표 높이로 곧게 내린다.
    옮기는 동안 높이가 바뀌지 않아 대각선으로 내려가며 다가가지 않고, 목표에는 바로 위에서 내려간다(2026-12-14 Lee:
    팔 칸의 g로 원점에서 pick_cyl에 가면 대각선으로 내려가며 다가갔다). 집어서 놓기와 같은 방식이다."""
    safe = _need(s, "safe_z_mm", "안전 높이")
    _check_z(s, pose["z"], "목표")
    _check_z(s, safe, "안전 높이")
    now = status["pose"]
    travel = travel_height(s, now["z"], pose["z"])
    return [("move", _lift(now, travel), feed),
            ("move", dict(pose, z=travel), feed),
            ("move", dict(pose), feed)]


def _plan_move(cmd, status, s, poses, own_line):
    belt = None
    if "name" in cmd:
        pose, belt = _saved(poses, cmd["name"], "자리 '%s'가 저장돼 있지 않다" % cmd["name"])
    else:
        p = cmd["pose"]
        pose = {"x": _num(p["x"], "x"), "y": _num(p["y"], "y"), "z": _num(p["z"], "z"),
                "a": _num(p.get("a", 0.0), "a"), "b": _num(p.get("b", 0.0), "b"),
                "c": _num(p.get("c", status["pose"]["c"]), "c")}
    steps = _lift_over(status, s, pose, s["feed_mm_min"])
    if belt and belt != own_line:
        # 다른 컨트롤러의 벨트 위 자리다. 그 벨트가 돌 수 있으니 목표 위 안전 높이(목표가 더 높으면 목표 높이)까지만
        # 곧게 내려가 멈춘다. 안전 높이 아래로 가지 않으니 벨트를 잡지 않는다.
        stop_z = max(s["safe_z_mm"], pose["z"])
        steps = steps[:2]
        if steps[-1][1]["z"] > stop_z:
            steps.append(("move", dict(pose, z=stop_z), s["feed_mm_min"]))
        if stop_z > pose["z"]:
            steps.insert(0, ("note", FOREIGN_MOVE_NOTE))
    return steps


def _plan_pick_place(cmd, status, s, poses, calib, own_line):
    """집어서 놓기 단계. 집는 자리와 놓는 자리에는 늘 바로 위에서 곧게 내려간다(옆에서 들어가지 않는다).
    옆으로 옮기는 구간은 그 자리 높이 + 접근(approach_mm)보다 낮게 지나가지 않는다."""
    _need(s, "safe_z_mm", "안전 높이")
    _need(s, "z_min_mm", "Z 하한")
    pick, pick_belt = _spot(cmd["pick"], status, s, poses, calib, "pick")
    place, place_belt = _spot(cmd["place"], status, s, poses, calib, "place")
    safe, fast = s["safe_z_mm"], s["feed_mm_min"]
    slow, up = s["slow_feed_mm_min"], s["approach_mm"]
    for pose, what in ((pick, "pick"), (place, "place")):
        _check_z(s, pose["z"], what)
    _check_z(s, safe, "안전 높이")
    carry = s.get("carry_mm")
    if carry is not None:
        try:
            carry = _num(carry, "carry_mm")
        except ValueError:
            raise JobRejected("config/arms.json의 carry_mm이 숫자가 아니다: %r" % (carry,))
        if carry <= 0:
            raise JobRejected("config/arms.json의 carry_mm은 0보다 커야 한다: %g" % carry)
    floor = s.get("carry_z_mm")
    if floor is not None:
        try:
            floor = _num(floor, "carry_z_mm")
            cap = None if s.get("travel_max_mm") is None else _num(s["travel_max_mm"], "travel_max_mm")
        except ValueError as exc:
            raise JobRejected("config/arms.json: %s" % exc)
        if cap is not None and floor > cap + 1e-9:
            raise JobRejected("config/arms.json의 carry_z_mm %.1f이 위 조명 아래 상한 travel_max_mm %.1f보다 높다"
                              % (floor, cap))
    now = status["pose"]
    # 남의 벨트에서 집으면 처음부터 잡는다. 남의 벨트 위에 놓기만 하면 놓는 자리 위에 온 뒤에만 잡고, 놓고 올라오면
    # 바로 푼다(2026-12-16 Lee: arm2가 line1에서 집고 옮기는 내내 line2가 서 있었다).
    steps = _holds([pick_belt], own_line)
    late = [h for h in _holds([place_belt], own_line) if h not in steps]
    last = [None]

    def move(pose, feed):
        # 바로 앞 목표와 같은 자리면 보내지 않는다(높이가 겹칠 때 생기는 빈 이동)
        key = (round(pose["x"], 3), round(pose["y"], 3), round(pose["z"], 3))
        if key != last[0]:
            steps.append(("move", pose, feed))
            last[0] = key

    # 집으러 가기: 지금 자리에서 옮기는 높이(travel_height: 떠나는 자리·집는 자리 모두 접근만큼 위, 조명 아래 상한)로
    # 곧게 오르거나 내려, 그 높이로 집는 자리 위로 옮긴 뒤, 접근 높이까지 빠르게, 집는 높이까지 천천히 곧게 내려간다.
    go_in = travel_height(s, now["z"], pick["z"])
    move(_lift(now, go_in), fast)
    move(dict(pick, z=go_in), fast)
    move(dict(pick, z=pick["z"] + up), fast)
    move(dict(pick), slow)
    steps += [("pump", "on"), ("sleep", s["grip_wait_sec"])]
    # 들고 옮기기: 집은 자리에서 곧게 든 뒤 그 높이로 놓는 자리 위로 옮긴다.
    if carry is None:
        travel = max(safe, pick["z"] + up, place["z"] + up)     # 안전 높이로 올라가 옮긴다
        move(dict(pick, z=travel), fast)
    else:
        # 집는 높이·놓는 높이 가운데 높은 쪽 + carry까지만 곧게 든다(흡착한 채라 천천히)
        travel = max(pick["z"], place["z"]) + carry
        move(dict(pick, z=travel), slow)
    if floor is not None and floor > travel:
        # 처음 떼어 드는 구간만 천천히 했으니, 바닥 높이까지는 집은 자리에서 곧게 빠르게 든다
        travel = floor
        move(dict(pick, z=travel), fast)
    move(dict(place, z=travel), fast)
    steps += late
    # 놓기: 놓는 자리 위에서 접근 높이까지 빠르게, 놓는 높이까지 천천히 곧게 내려간다.
    if travel > place["z"] + up:
        move(dict(place, z=place["z"] + up), fast)
    move(dict(place), slow)
    steps += [("pump", "blow"), ("sleep", BLOW_SEC), ("pump", "off")]
    move(dict(place, z=max(safe, place["z"] + up)), fast)
    steps += [("release", line) for _, line in late]
    return steps


def plan_job(cmd, status, s, poses, calib, own_line):
    # /armN/cmd는 바깥 입력이라 형식이 틀려도 JobRejected로만 알린다.
    try:
        return _plan(cmd, status, s, poses, calib, own_line)
    except (KeyError, TypeError, ValueError, AttributeError) as exc:
        raise JobRejected("명령 형식이 맞지 않는다: %s %s" % (type(exc).__name__, exc)) from exc


def _plan(cmd, status, s, poses, calib, own_line):
    op = cmd.get("op")
    if op not in ("jog", "jog_joint", "move", "pump", "pick_place", "home", "resume"):
        raise JobRejected("모르는 명령 '%s'" % op)
    if op == "resume":
        if status is None:
            raise JobRejected("팔이 답하지 않는다")
        if status["state"] != "Hold":
            raise JobRejected("일시 정지 풀기는 Hold일 때만 보낸다(지금 %s)" % status["state"])
        return [("resume",)]
    why = _ready(status, allow_alarm=(op == "home"))
    if why is not None:
        raise JobRejected(why or "움직이는 중이라 받지 않는다")
    if op == "home":
        return [("home",)]
    if op == "pump":
        mode = cmd.get("mode")
        if mode not in ("on", "off", "blow"):
            raise JobRejected("모르는 펌프 모드 '%s'(on, off, blow)" % mode)
        return [("pump", mode)]
    if op == "jog":
        d = [_num(cmd.get(k, 0.0), k) for k in ("dx", "dy", "dz", "dc")]
        if s.get("z_min_mm") is not None and d[2] < 0 and status["pose"]["z"] + d[2] < s["z_min_mm"]:
            raise JobRejected("Z가 하한 %.1f mm 아래로 간다. config/arms.json의 z_min_mm" % s["z_min_mm"])
        return [("jog", d[0], d[1], d[2], d[3], s["feed_mm_min"])]
    if op == "jog_joint":
        joint = cmd.get("joint")
        if joint not in range(1, 7):
            raise JobRejected("관절 번호 %s는 1~6이어야 한다" % joint)
        feed = s.get("joint_feed_deg_min") or DEFAULT_JOINT_FEED
        return [("jog_joint", joint, _num(cmd["deg"], "deg"), feed)]
    if op == "move":
        return _plan_move(cmd, status, s, poses, own_line)
    return _plan_pick_place(cmd, status, s, poses, calib, own_line)
