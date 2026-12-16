# 부품 표: 종류마다 색·모양 지문·집는 자세·놓을 자리를 config/parts.json에 둔다(부품 구별·이송 계획,
# docs/superpowers/plans/2026-12-10-parts-sort.md). 종류 하나를 더하는 일은 표에 한 줄을 더하는 것이다.
#
#   {"parts": {"3_under_L": {"color": "BLUE", "shape": {"w": [110.0, 0.8], "sol": [0.62, 0.01], …},
#                            "pick": "pick_3_under_L", "place": "poly_drop", "samples": 15, "time": "…"},
#              "cylinder":  {…, "pick": "pick_cyl", "place": "roller"}}}
#
# "look"은 사람이 보는 생김새다(예: "빨강 H 모양"). 구별에는 쓰지 않고, 현장에서 어느 부품이 어느 종류인지
# 알아보는 기록이다(PC 모델 이름표를 붙일 때도 쓴다). 다시 가르쳐도 남는다.
#
# 모양 지문은 값마다 [가운데값, 흔들림]이다. 가르칠 때 부품을 여러 번 놓고 모은다(arm_cmd.py <팔> learn <종류>).
# 구별은 이렇게 한다.
#   1. 카메라가 색 이름(RED·BLUE·GREEN·YELLOW)으로 내면 그 색의 종류만 후보로 둔다. OBJ처럼 색이 없으면 모두 후보다.
#   2. 후보마다 모양 값의 차이를 흔들림으로 나눠 평균 낸 거리를 잰다(흔들림이 너무 작으면 바닥값을 쓴다).
#   3. 가장 가까운 종류가 MAX_DIST 안이고, 2등과 MIN_GAP 넘게 떨어져야 그 종류다. 아니면 "모름"으로 집지 않는다.
# 놓는 방향을 정해 두니 가로·세로(w, h)도 지문에 넣는다. 방향이 다르면 w·h가 달라져 멀어진다.
#
#   python3 parts_table.py                          # 표를 보인다
#   python3 parts_table.py look 4_tank 빨강 H 모양    # 그 종류의 생김새를 적는다
#   python3 parts_table.py pick 5_rear pick_4_tank     # 집는 자세를 다른 종류와 같이 쓴다(집는 점이 같은 자리일 때)
#   python3 parts_table.py place 5_rear poly_drop_2    # 놓을 자리를 바꾼다
#   python3 parts_table.py judge cyl_yellow M1         # 롤러에 올린 이 원기둥을 M1 기준으로 판정한다(없으면 색으로 고름)

import json
import math
import sys
import time
from pathlib import Path

import part_shapes

ROOT = Path(__file__).resolve().parent
TABLE = ROOT / "config" / "parts.json"
COLORS = ("RED", "BLUE", "GREEN", "YELLOW")
# 구별에 쓰는 모양 값. 회전각(rot)은 0°/180° 근처에서 뒤집혀 쓰지 않는다.
FEATURES = ("w", "h", "px", "M", "m", "sol", "den", "per")
# 흔들림 바닥: 가운데값의 이 비율과 이 값 가운데 큰 것. 가르칠 때 흔들림이 0이어도 거리가 터지지 않게 한다.
REL_FLOOR = 0.03
ABS_FLOOR = {"w": 1.0, "h": 1.0, "px": 30.0, "M": 1.0, "m": 1.0, "sol": 0.02, "den": 0.02, "per": 5.0}
MAX_DIST = 3.0      # 이보다 멀면 어느 종류도 아니다
MIN_GAP = 1.0       # 1등과 2등의 거리 차이가 이보다 작으면 헷갈린다


def load(path=None):
    path = Path(path) if path else TABLE
    if not path.exists():
        return {"parts": {}}
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    data.setdefault("parts", {})
    return data


def save(table, path=None):
    path = Path(path) if path else TABLE
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(table, f, ensure_ascii=False, indent=2)
        f.write("\n")


def learn(table, kind, color, shapes, pick=None, place=None):
    """그 종류의 지문을 shapes(여러 장의 모양 값 사전)로 새로 적은 새 표를 돌려준다. 집는·놓는 자리는 주지 않으면
    이미 적힌 값, 없으면 pick_<종류>·poly_drop이다."""
    if not shapes:
        raise ValueError("모양 값이 없다. 카메라가 모양 값을 내는지(camera-obj.py) 본다")
    summary = part_shapes.summarize(shapes)
    old = table.get("parts", {}).get(kind, {})
    entry = {
        "color": color if color in COLORS else None,
        "shape": {k: [round(m, 3), round(sd, 3)] for k, (m, sd) in summary.items() if k in FEATURES},
        "pick": pick or old.get("pick") or "pick_%s" % kind,
        "place": place or old.get("place") or "poly_drop",
        "samples": len(shapes),
        "time": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
    }
    for keep in ("look", "judge_type"):
        if old.get(keep):
            entry[keep] = old[keep]
    out = json.loads(json.dumps(table))
    out.setdefault("parts", {})[kind] = entry
    return out


def set_look(table, kind, text):
    """그 종류의 생김새(사람이 보는 글)를 적은 새 표. 빈 글이면 지운다. 가르친 적 없는 종류면 ValueError."""
    if kind not in table.get("parts", {}):
        raise ValueError("%s는 아직 가르치지 않았다(arm_cmd.py <팔> learn %s 먼저)" % (kind, kind))
    out = json.loads(json.dumps(table))
    text = (text or "").strip()
    if text:
        out["parts"][kind]["look"] = text
    else:
        out["parts"][kind].pop("look", None)
    return out


def set_spot(table, kind, which, spot):
    """그 종류의 집는(which="pick")·놓는(which="place") 자리 이름을 바꾼 새 표. 다시 가르쳐도 남는다."""
    if which not in ("pick", "place"):
        raise ValueError("pick 또는 place다: %r" % (which,))
    if kind not in table.get("parts", {}):
        raise ValueError("%s는 아직 가르치지 않았다(arm_cmd.py <팔> learn %s 먼저)" % (kind, kind))
    if not spot or not spot.strip():
        raise ValueError("자리 이름이 비었다")
    out = json.loads(json.dumps(table))
    out["parts"][kind][which] = spot.strip()
    return out


def set_judge(table, kind, judge_type):
    """롤러에 올린 이 종류의 원기둥을 판정할 종류(cylinder_judge의 M1·M2·M3)를 적은 새 표. "none"이면 지운다.
    없으면 판정이 원기둥 색으로 종류를 고르는데, 노란 NG-M1은 색이 M3(빨강)에 가까워 M3 기준으로 보고 불량을 놓쳤다
    (2026-12-15). 다시 가르쳐도 남는다."""
    if kind not in table.get("parts", {}):
        raise ValueError("%s는 아직 가르치지 않았다(arm_cmd.py <팔> learn %s 먼저)" % (kind, kind))
    judge_type = (judge_type or "").strip()
    if not judge_type:
        raise ValueError("판정 종류가 비었다(M1·M2·M3, 지우려면 none)")
    out = json.loads(json.dumps(table))
    if judge_type.lower() == "none":
        out["parts"][kind].pop("judge_type", None)
    else:
        out["parts"][kind]["judge_type"] = judge_type
    return out


def name_with_look(table, kind):
    """'4_tank(빨강 H 모양)'처럼 생김새를 붙인 이름. 생김새가 없으면 이름만."""
    look = table.get("parts", {}).get(kind, {}).get("look")
    return "%s(%s)" % (kind, look) if look else kind


def distance(entry, shape):
    """지문과 모양 값 사이 거리. 둘 다 가진 값만 쓴다. 쓸 값이 없으면 inf."""
    terms = []
    for k, (med, sd) in entry.get("shape", {}).items():
        if k not in FEATURES or k not in shape:
            continue
        floor = max(abs(med) * REL_FLOOR, ABS_FLOOR.get(k, 0.0))
        terms.append(((shape[k] - med) / max(sd, floor)) ** 2)
    return math.sqrt(sum(terms) / len(terms)) if terms else float("inf")


def classify(table, name, shape):
    """카메라가 낸 이름(색 이름이거나 OBJ)과 모양 값으로 종류를 고른다.
    (종류 또는 None, 이유, [(거리, 종류) 가까운 순])."""
    parts = table.get("parts", {})
    cands = {k: e for k, e in parts.items()
             if name not in COLORS or e.get("color") in (None, name)}
    if not cands:
        why = "가르친 종류가 없다" if not parts else "%s 색으로 가르친 종류가 없다" % name
        return None, why, []
    ranked = sorted((distance(e, shape), k) for k, e in cands.items())
    best_d, best = ranked[0]
    if best_d > MAX_DIST:
        return None, "어느 종류와도 멀다(가장 가까운 %s, 거리 %.1f > %.1f)" % (best, best_d, MAX_DIST), ranked
    if len(ranked) > 1 and ranked[1][0] - best_d < MIN_GAP:
        return None, "%s와 %s가 헷갈린다(거리 %.1f, %.1f)" % (best, ranked[1][1], best_d, ranked[1][0]), ranked
    return best, "", ranked


def describe(table):
    lines = []
    for k, e in sorted(table.get("parts", {}).items()):
        sh = e.get("shape", {})
        lines.append("%-14s 색 %-6s 집기 %-16s 놓기 %-10s w %s h %s px %s sol %s (%s장, %s)" % (
            k, e.get("color") or "-", e.get("pick"), e.get("place"),
            *("%.0f" % sh[f][0] if f in sh else "-" for f in ("w", "h", "px")),
            "%.2f" % sh["sol"][0] if "sol" in sh else "-", e.get("samples"), e.get("time"))
            + ("  판정 %s" % e["judge_type"] if e.get("judge_type") else "")
            + ("  생김새: %s" % e["look"] if e.get("look") else ""))
    return "\n".join(lines) if lines else "가르친 종류가 없다(config/parts.json)"


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if not argv:
        print(describe(load()))
        return 0
    if argv[0] == "look" and len(argv) >= 2:
        try:
            table = set_look(load(), argv[1], " ".join(argv[2:]))
        except ValueError as e:
            print(e)
            return 1
        save(table)
        print(describe({"parts": {argv[1]: table["parts"][argv[1]]}}))
        return 0
    if argv[0] in ("pick", "place") and len(argv) == 3:
        try:
            table = set_spot(load(), argv[1], argv[0], argv[2])
        except ValueError as e:
            print(e)
            return 1
        save(table)
        print(describe({"parts": {argv[1]: table["parts"][argv[1]]}}))
        try:
            import arm_teleop
            if not any(argv[2] in spots for spots in arm_teleop.load_poses().values()):
                print("주의: '%s'는 아직 어느 팔에도 저장돼 있지 않다. sort 전에 가르친다" % argv[2])
        except Exception:
            pass
        return 0
    if argv[0] == "judge" and len(argv) == 3:
        try:
            table = set_judge(load(), argv[1], argv[2])
        except ValueError as e:
            print(e)
            return 1
        save(table)
        print(describe({"parts": {argv[1]: table["parts"][argv[1]]}}))
        return 0
    print("쓰는 법: parts_table.py [look <종류> <생김새…> | pick <종류> <자리> | place <종류> <자리> | "
          "judge <종류> <M1|M2|M3|none>]")
    return 1


if __name__ == "__main__":
    sys.exit(main())
