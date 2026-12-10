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
#   python3 cell_state.py              # 지금 상태를 보인다

import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
STATE = ROOT / "state" / "cell_state.json"
ROLLER_SPOT = "roller"          # 롤러 위 자리의 저장 이름(config/arm_poses.json)
DEFAULTS = {"roller_occupied": False, "roller_time": None, "roller_by": None}


def load(path=None):
    """상태 사전. 파일이 없거나 깨졌으면 처음 값이다."""
    path = Path(path) if path else STATE
    state = dict(DEFAULTS)
    try:
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
        if isinstance(data, dict):
            state.update(data)
    except (OSError, ValueError):
        pass
    state["roller_occupied"] = bool(state.get("roller_occupied"))
    return state


def set_roller(occupied, by, path=None):
    """roller_occupied를 바꿔 쓰고 새 상태를 돌려준다. by는 누가 바꿨는지(작업 id, 사람)."""
    path = Path(path) if path else STATE
    state = load(path)
    state.update(roller_occupied=bool(occupied), roller_time=time.strftime("%Y-%m-%dT%H:%M:%S%z"), roller_by=by)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(state, f, ensure_ascii=False, indent=2)
        f.write("\n")
    tmp.replace(path)     # 쓰다 끊겨도 반쯤 쓴 파일이 남지 않게
    return state


def describe(state):
    text = "롤러 위 원기둥: %s" % ("있음" if state["roller_occupied"] else "없음")
    if state.get("roller_time"):
        text += " (%s, %s)" % (state["roller_time"], state.get("roller_by") or "-")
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


def main():
    print(describe(load()))
    return 0


if __name__ == "__main__":
    sys.exit(main())
