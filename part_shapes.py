# camera-obj.py가 낸 BLOCKS 줄에서 물건마다 가운데와 모양 값을 읽는다(부품 구별용).
#   "OBJ@198,163;px=3920;w=112;h=49;rot=4;el=0.55;den=0.71;sol=0.88;conv=0.92;rnd=0.40;per=330;M=114;m=50"
# 값의 뜻은 camera-obj.py 머리 주석에 있다. 모양 값이 없는 줄("OBJ@198,163", camera-ros.py 블럭)도 읽는다.
#
#   from part_shapes import parse
#   parse("OBJ@198,163;px=3920;rot=4")  →  [{"name": "OBJ", "u": 198, "v": 163, "shape": {"px": 3920.0, "rot": 4.0}}]

import re
import statistics

SHAPE_RE = re.compile(r"([A-Z]+)@(-?\d+),(-?\d+)((?:;[A-Za-z]+=-?\d+(?:\.\d+)?)*)")
VALUE_RE = re.compile(r";([A-Za-z]+)=(-?\d+(?:\.\d+)?)")


def parse(text):
    """BLOCKS 뒤의 글을 물건 목록으로. 물건마다 {"name", "u", "v", "shape": {값 이름: 숫자}}."""
    out = []
    for name, u, v, rest in SHAPE_RE.findall(text):
        out.append({"name": name, "u": int(u), "v": int(v),
                    "shape": {k: float(x) for k, x in VALUE_RE.findall(rest)}})
    return out


def summarize(shapes):
    """같은 물건을 여러 장 본 모양 값들에서 값마다 (가운데값, 흔들림=표준편차)를 낸다."""
    keys = sorted(set().union(*[s.keys() for s in shapes])) if shapes else []
    out = {}
    for k in keys:
        values = [s[k] for s in shapes if k in s]
        out[k] = (statistics.median(values), statistics.pstdev(values) if len(values) > 1 else 0.0)
    return out
