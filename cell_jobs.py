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


def _spot(spec, status, s, poses, calib, label):
    """pick·place 한 곳을 (pose, belt)로 푼다. 좌표는 보정 범위 안이어야 한다."""
    if "name" in spec:
        pose, belt = _saved(poses, spec["name"], "%s 자리 '%s'가 저장돼 있지 않다" % (label, spec["name"]))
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


def _lift_over(status, s, pose, feed):
    """지금 XY에서 안전 높이로 올라 → 목표 XY 위로 → 목표 높이로 내린다."""
    safe = _need(s, "safe_z_mm", "안전 높이")
    _check_z(s, pose["z"], "목표")
    _check_z(s, safe, "안전 높이")
    now = status["pose"]
    first = max(safe, now["z"])         # 지금 높이가 안전 높이보다 높으면 내려가지 않는다
    travel = max(safe, pose["z"])       # 목표가 더 높으면 옆으로는 그 높이에서 옮긴다
    return [("move", _lift(now, first), feed),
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
        # 다른 컨트롤러의 벨트 위 자리다. 그 벨트가 돌 수 있으니 내려가지 않고 목표 위
        # 안전 높이(목표가 더 높으면 목표 높이)에서 멈춘다. 안전 높이 아래로 가지 않으니 벨트를 잡지 않는다.
        steps = steps[:2]
        if steps[-1][1]["z"] > pose["z"]:
            steps.insert(0, ("note", FOREIGN_MOVE_NOTE))
    return steps


def _plan_pick_place(cmd, status, s, poses, calib, own_line):
    _need(s, "safe_z_mm", "안전 높이")
    _need(s, "z_min_mm", "Z 하한")
    pick, pick_belt = _spot(cmd["pick"], status, s, poses, calib, "pick")
    place, place_belt = _spot(cmd["place"], status, s, poses, calib, "place")
    safe, fast = s["safe_z_mm"], s["feed_mm_min"]
    slow, up = s["slow_feed_mm_min"], s["approach_mm"]
    for pose, what in ((pick, "pick"), (place, "place")):
        _check_z(s, pose["z"], what)
    _check_z(s, safe, "안전 높이")
    now = status["pose"]
    first = max(safe, now["z"])
    pick_up = max(safe, pick["z"])
    place_up = max(safe, place["z"])
    steps = _holds([pick_belt, place_belt], own_line)
    steps += [("move", _lift(now, first), fast),
              ("move", dict(pick, z=pick_up), fast),
              ("move", dict(pick, z=pick["z"] + up), fast),
              ("move", dict(pick), slow),
              ("pump", "on"), ("sleep", s["grip_wait_sec"]),
              ("move", dict(pick, z=pick_up), fast),
              ("move", dict(place, z=place_up), fast),
              ("move", dict(place, z=place["z"] + up), fast),
              ("move", dict(place), slow),
              ("pump", "blow"), ("sleep", BLOW_SEC), ("pump", "off"),
              ("move", dict(place, z=place_up), fast)]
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
