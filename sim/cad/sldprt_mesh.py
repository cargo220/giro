#!/usr/bin/env python3
# SolidWorks 파트 파일(.SLDPRT)에 저장된 화면용 면 분할을 시편 메시(STL)로 꺼내고 부품 표(parts.json)에 적는다.
#
#   python3 sim/cad/sldprt_mesh.py ~/Downloads/*.SLDPRT --out sim/models/giro_parts
#
# 파트 파일의 Contents/DisplayLists 구역에 조립 파일과 같은 면 블록이 들어 있어 sldasm_mesh.py의 함수로 읽는다.
# 부품 좌표계는 SolidWorks 그대로가 아니라, 벨트에 놓기 좋게 돌리고 범위 가운데를 원점으로 옮긴다.
#   round  두 짧은 변이 같은 부품(머플러 원기둥). 축을 y로 둔다. 벨트에 yaw 0으로 놓으면 축이 벨트 폭 방향이다
#   panel  가장 얇은 변이 2 cm보다 얇은 부품(카울 패널). 얇은 쪽을 z, 긴 쪽을 x로 둔다.
#          가운데가 둘레보다 높은 쪽(볼록한 바깥 면)이 위로 오게 한다
# 이름이 NG_로 시작하면 결함품이다. 이름 끝의 dent(찍힘)·warp(휨) 숫자를 결함 크기로 적는다(팀 표기, 아마 mm).
#
# 내보내는 것
#   meshes/<파일 이름>.stl  부품 좌표계(m) 메시
#   parts.json              부품마다 모양, 크기(m), 질량 어림값, 결함, SolidWorks 좌표 → 부품 좌표 변환.
#                           있던 표에 더하거나 고쳐 쓰므로 파일을 나눠 꺼내도 된다

import argparse
import json
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sldasm_mesh import faces, sections, write_stl  # noqa: E402

# 질량은 3D 프린트(PLA, 1.24 g/cm³)로 보고 부피에서 어림한 값이다. 실물을 달면 고친다.
MASS = {"round": 0.03, "panel": 0.005}
DEFECT = re.compile(r"_(dent|warp)(\d+(?:\.\d+)?)$")


def read_part(path):
    secs = dict(sections(Path(path).read_bytes()))
    if "Contents/DisplayLists" not in secs:
        raise ValueError("DisplayLists 구역이 없다")
    dl = secs["Contents/DisplayLists"]
    fs = faces(dl, 0, len(dl))
    if not fs:
        raise ValueError("면 분할을 못 찾았다")
    offs = np.cumsum([0] + [len(p) for p, _ in fs[:-1]])
    pts = np.concatenate([p for p, _ in fs])
    tris = np.concatenate([t + k for (_, t), k in zip(fs, offs)])
    return pts, tris, len(fs)


def orientation(pts):
    """(모양, 3×3 회전). 부품 좌표 = R · SolidWorks 좌표."""
    ext = pts.max(0) - pts.min(0)
    e = np.eye(3)
    order = np.argsort(ext)                      # 짧은 변부터
    if ext[order[0]] < 0.02:
        thin, mid, long_ = order
        R = np.array([e[long_], e[mid], e[thin]])
        if np.linalg.det(R) < 0:
            R[1] *= -1
        # 볼록한 면이 위로: 둘레 띠(바깥 4 mm)가 가운데보다 높으면 x축으로 뒤집는다
        q = pts @ R.T
        lo, hi = q.min(0), q.max(0)
        rim = np.zeros(len(q), bool)
        for i in (0, 1):
            rim |= (q[:, i] < lo[i] + 0.004) | (q[:, i] > hi[i] - 0.004)
        centre = np.all(np.abs(q[:, :2] - (lo[:2] + hi[:2]) / 2) < 0.15 * (hi[:2] - lo[:2]), axis=1)
        if q[rim, 2].mean() > q[centre, 2].mean():
            R[1] *= -1
            R[2] *= -1
        return "panel", R
    if abs(ext[order[0]] - ext[order[1]]) < 0.001:
        a, b = sorted(order[:2])
        R = np.array([e[a], e[order[2]], e[b]])
        if np.linalg.det(R) < 0:
            R[0] *= -1
        return "round", R
    raise ValueError("원기둥도 얇은 패널도 아니다(크기 mm %s)" % np.round(ext * 1000, 1))


def main():
    ap = argparse.ArgumentParser(description="SLDPRT의 면 분할을 시편 메시와 부품 표로 꺼낸다")
    ap.add_argument("parts", nargs="+", help=".SLDPRT 파일들")
    ap.add_argument("--out", required=True, help="부품 폴더(예: sim/models/giro_parts)")
    args = ap.parse_args()

    out = Path(args.out)
    (out / "meshes").mkdir(parents=True, exist_ok=True)
    table_path = out / "parts.json"
    table = json.loads(table_path.read_text(encoding="utf-8")) if table_path.exists() else {}
    for path in args.parts:
        name = Path(path).stem
        try:
            pts, tris, nfaces = read_part(path)
            shape, R = orientation(pts)
        except ValueError as err:
            print("건너뛴다 %s: %s" % (name, err), file=sys.stderr)
            continue
        q = pts @ R.T
        centre = (q.min(0) + q.max(0)) / 2
        q -= centre
        write_stl(out / "meshes" / ("%s.stl" % name), q, tris, name)
        size = q.max(0) - q.min(0)
        entry = {"source": Path(path).name, "shape": shape, "size": size.round(5).tolist(),
                 "mass": MASS[shape], "faces": nfaces, "triangles": int(len(tris)),
                 "rotation": R.astype(int).tolist(), "offset": (-centre).round(6).tolist()}
        m = DEFECT.search(name)
        if name.startswith("NG_") and m:
            entry["defect"] = {"type": m.group(1), "size": float(m.group(2))}
        table[name] = entry
        print("%-24s %-5s 면 %3d  삼각형 %5d  크기 mm %s%s" % (
            name, shape, nfaces, len(tris), np.round(size * 1000, 1),
            "  결함 %s %s" % (entry["defect"]["type"], entry["defect"]["size"]) if "defect" in entry else ""))
    table = dict(sorted(table.items()))
    table_path.write_text(json.dumps(table, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
