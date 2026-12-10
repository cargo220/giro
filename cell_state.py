# 셀의 상태 변수. 카메라로 보지 않고 작업 결과로 정하는 값을 파일 하나에 둔다.
# 파일은 state/cell_state.json이고 git에 넣지 않는다(.gitignore). 없으면 처음 값으로 본다.
#
#   roller_occupied  롤러 위에 원기둥이 있는가(처음 값 False).
#     - 집어서 놓기가 roller 자리에 놓고 성공하면 True, roller 자리에서 집고 성공하면 False가 된다(cell_core.py).
#     - roller에 이미 있으면 거기 놓는 작업을, 비어 있으면 거기서 집는 작업을 받지 않는다.
#     - 작업이 중간에 실패하면 바꾸지 않는다. 원기둥이 어디 있는지 보고 사람이 고친다.
#     - 손으로 올리거나 치웠으면 python3 arm_cmd.py <팔> roller full|empty로 고친다.
#
# 롤러 위 원기둥의 불량 검사(롤러로 돌리며 찍기)는 roller_occupied가 True이고 팔이 롤러 위에서 비켜 있을 때만 한다.
# 팔이 롤러 위에 있으면 위 조명을 가려 반사 띠가 보이지 않는다(2026-12-10 Lee).
#
#   queues  다른 벨트로 보낸 부품의 순서 기록. {"line2": [{"kind", "color", "look", "pick", "place", "time", "by"}, …]}
#     - 놓는 자리가 다른 라인의 벨트 위(자리의 belt 표시)인 집어서 놓기가 성공하면 그 라인 줄 끝에 더한다(cell_core.py).
#       부품의 종류·색은 작업에 실어 보낸 item(arm_cmd.py sort)에서 온다.
#     - 그 라인의 카메라·팔은 맨 앞을 "다음에 올 부품"의 기댓값으로 보고, 다 쓰면 꺼낸다(queue_pop).
#       종류로 검사 기준을 고르고, 모양으로 집는 자세, 색으로 바구니를 고른다(2026-12-10 Lee).
#     - 손으로 치웠거나 순서가 어긋났으면 python3 cell_state.py pop|clear <라인>으로 고친다.
#
#   python3 cell_state.py              # 지금 상태를 보인다
#   python3 cell_state.py pop line2    # 그 라인 줄의 맨 앞을 꺼낸다
#   python3 cell_state.py clear line2  # 그 라인 줄을 비운다

import copy
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
STATE = ROOT / "state" / "cell_state.json"
ROLLER_SPOT = "roller"          # 롤러 위 자리의 저장 이름(config/arm_poses.json)
DEFAULTS = {"roller_occupied": False, "roller_time": None, "roller_by": None, "queues": {}}


def load(path=None):
    """상태 사전. 파일이 없거나 깨졌으면 처음 값이다."""
    path = Path(path) if path else STATE
    state = copy.deepcopy(DEFAULTS)
    try:
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
        if isinstance(data, dict):
            state.update(data)
    except (OSError, ValueError):
        pass
    state["roller_occupied"] = bool(state.get("roller_occupied"))
    if not isinstance(state.get("queues"), dict):
        state["queues"] = {}
    return state


def _now():
    return time.strftime("%Y-%m-%dT%H:%M:%S%z")


def _write(state, path):
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(state, f, ensure_ascii=False, indent=2)
        f.write("\n")
    tmp.replace(path)     # 쓰다 끊겨도 반쯤 쓴 파일이 남지 않게


def set_roller(occupied, by, path=None):
    """roller_occupied를 바꿔 쓰고 새 상태를 돌려준다. by는 누가 바꿨는지(작업 id, 사람)."""
    path = Path(path) if path else STATE
    state = load(path)
    state.update(roller_occupied=bool(occupied), roller_time=_now(), roller_by=by)
    _write(state, path)
    return state


def queue_push(line, item, by, path=None):
    """그 라인 순서 기록 끝에 item(사전)을 더한다. 놓은 시각(time)과 누가(by)를 붙인다. 더한 줄을 돌려준다."""
    path = Path(path) if path else STATE
    state = load(path)
    entry = dict(item or {}, time=_now(), by=by)
    state["queues"].setdefault(line, []).append(entry)
    _write(state, path)
    return entry


def queue_items(line, path=None):
    """그 라인 순서 기록(놓은 순서, 맨 앞이 먼저 놓은 것)."""
    return list(load(path)["queues"].get(line, []))


def queue_pop(line, path=None):
    """그 라인 순서 기록의 맨 앞을 꺼내 돌려준다. 비었으면 None."""
    path = Path(path) if path else STATE
    state = load(path)
    items = state["queues"].get(line, [])
    if not items:
        return None
    first = items.pop(0)
    _write(state, path)
    return first


def queue_clear(line, path=None):
    """그 라인 순서 기록을 비우고 지운 수를 돌려준다."""
    path = Path(path) if path else STATE
    state = load(path)
    n = len(state["queues"].get(line, []))
    state["queues"][line] = []
    _write(state, path)
    return n


def describe(state):
    text = "롤러 위 원기둥: %s" % ("있음" if state["roller_occupied"] else "없음")
    if state.get("roller_time"):
        text += " (%s, %s)" % (state["roller_time"], state.get("roller_by") or "-")
    for line, items in sorted(state.get("queues", {}).items()):
        names = ", ".join("%s(%s)" % (i.get("kind") or "?", i.get("color") or "-") for i in items)
        text += "\n%s 순서 기록: %s %d개%s" % (line, line, len(items), (" — " + names) if names else "")
    return text


def roller_rule(cmd, occupied):
    """집어서 놓기 cmd가 롤러 상태와 맞는지. (거절 이유 또는 None, 성공하면 바뀔 roller_occupied 또는 None)."""
    def name(key):
        spot = cmd.get(key)
        return spot.get("name") if isinstance(spot, dict) else None
    pick, place = name("pick"), name("place")
    if pick == ROLLER_SPOT and place == ROLLER_SPOT:
        return None, None
    if place == ROLLER_SPOT:
        if occupied:
            return ("롤러 위에 이미 원기둥이 있다(roller_occupied). 먼저 치우고, 손으로 치웠으면"
                    " arm_cmd.py <팔> roller empty로 고친다"), None
        return None, True
    if pick == ROLLER_SPOT:
        if not occupied:
            return ("롤러 위에 원기둥이 없다(roller_occupied). 손으로 올렸으면"
                    " arm_cmd.py <팔> roller full로 고친다"), None
        return None, False
    return None, None


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) == 2 and argv[0] == "pop":
        item = queue_pop(argv[1])
        print("꺼냈다: %s" % (json.dumps(item, ensure_ascii=False) if item else "비어 있다"))
    elif len(argv) == 2 and argv[0] == "clear":
        print("%s 순서 기록 %d개를 지웠다" % (argv[1], queue_clear(argv[1])))
    elif argv:
        print("쓰는 법: cell_state.py [pop|clear <라인>]")
        return 1
    print(describe(load()))
    return 0


if __name__ == "__main__":
    sys.exit(main())
