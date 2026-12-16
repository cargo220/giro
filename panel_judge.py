#!/usr/bin/env python3
# line2 패널 불량 판정: 앞뒤 촬영(line_controller_node.py sweep_inspect) 사진의 하얀 링 반사를 같은 벨트 위치의 정상품과 견준다.
# 설계: docs/superpowers/specs/2026-12-16-panel-sweep-judge-design.md, 과정·결과: docs/2026-12-16-line2-panel-judge.md
# 12-16 16:40부터 셀 흐름에 넣었다(Lee): arm_cmd.py sort loop의 line2가 Judge로 판정해 불량·모름은 basket_ng, 정상은 basket_poly.
#   python3 panel_judge.py build                    # 셀 기준값 models/panel_judge.json(정상품을 하나씩 빼고 견줌, 약 2분)
#   python3 panel_judge.py check <폴더…>            # 셀과 같은 빠른 판정으로 판정해 본다
#
#   python3 panel_judge.py evaluate                 # 이름표(dataset/sweep/labels.json)대로 모양마다 기준값을 잡고 불량을 판정, 그림까지
#   python3 panel_judge.py judge dataset/sweep/<시각> --shape H   # 폴더 하나를 그 모양의 정상품과 견준다
#
# 방식
#   - 하얀 반사 지도: 세 채널 최솟값. 색 플라스틱은 한 채널이 낮아 어둡고 링 조명이 비친 하얀 반사만 밝아, 패널 색과 상관없다.
#     (모은 불량품이 모두 파랑이라 색을 보면 "파랑이면 불량"만 배운다)
#   - 패널 영역: 채도·밝기로 찾은 가장 큰 덩어리 + 그 안의 하얀 반사 + 구멍 메움. 가운데를 중심으로 CROP 크기로 잘라 자리를 맞추고,
#     윤곽 가장자리(EDGE px)는 뺀다(놓임 차이).
#   - 앞으로 가는 구간(leg 1) 사진마다, 정상품 폴더에서 벨트 위치가 OFFSET_TOL 안인 사진과 ±SHIFT px 옮겨 가며 견준다.
#     차이를 BOX×BOX로 평균한 최댓값이 그 사진 점수(가장 잘 맞는 자리, 가장 닮은 정상품). 윤곽 겹침이 MIN_IOU 아래면 견주지 않는다
#     (방향이 다르거나 좌우 짝).
#   - 폴더 점수: 사진 점수의 최댓값. 기준값: 모양마다 정상품을 하나씩 빼고 나머지와 견준 폴더 점수의 최댓값 × MARGIN.

import argparse
import json
import sys
import time
from collections import namedtuple
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent
SWEEP = ROOT / "dataset" / "sweep"
CROP = (120, 150)        # 자른 패널 높이·너비 px
SAT_MIN, VAL_MIN = 70, 60
WHITE_MIN = 170          # 패널 안 하얀 반사로 볼 세 채널 최솟값
LEFT_CUT = 45            # 화면 왼쪽 끝 링 조명 자체는 뺀다
# 패널을 찾는 벨트 띠(화면 y). 그 밖 탁자 위 물건은 빼고 찾는다(2026-12-16 15:19 왼쪽 위 탁자의 파란 물건을 패널로 잡았다)
BELT_Y = (35, 215)
EDGE = 7                 # 윤곽 가장자리를 깎는 칸(놓임 차이)
BLUR_SIGMA = 1.0
SHIFT = 3
BOX = 5
OFFSET_TOL = 1.5         # mm
MIN_IOU = 0.80
MAX_ROT = 20.0           # 돌려 맞출 기울기 상한(°). 그보다 크면 놓인 방향이 다른 것으로 본다
ROT_STEP = 2.0
MIN_OVERLAP = 300        # 견줄 겹친 픽셀 수 하한
MARGIN = 1.15
LEG = 1                  # 앞으로 가는 구간(뒤 끝 → 앞 끝)이 둘레 전체를 한 번 지난다
SHAPES = ("H", "boomerang", "shield", "U")

Refl = namedtuple("Refl", "refl mask center")
Frame = namedtuple("Frame", "offset file r")


def panel_mask(img):
    """BGR 사진에서 패널 영역(0/1). 없으면 None."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    col = ((hsv[..., 1] > SAT_MIN) & (hsv[..., 2] > VAL_MIN)).astype(np.uint8)
    col[:, :LEFT_CUT] = 0
    col[:BELT_Y[0]] = 0
    col[BELT_Y[1]:] = 0
    n, lbl, st, _ = cv2.connectedComponentsWithStats(col)
    if n < 2:
        return None
    k = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
    if st[k, cv2.CC_STAT_AREA] < 400:
        return None
    m = (lbl == k).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((11, 11), np.uint8))
    white = (img.min(axis=2) >= WHITE_MIN).astype(np.uint8)
    white[:, :LEFT_CUT] = 0
    m = m | (cv2.dilate(m, np.ones((5, 5), np.uint8)) & white)      # 패널 위 하얀 반사는 채도가 낮다
    h, w = m.shape
    ff = m.copy()
    cv2.floodFill(ff, np.zeros((h + 2, w + 2), np.uint8), (0, 0), 1)
    return m | (1 - ff)                                               # 구멍 메우기


def reflection(img):
    """패널 가운데로 자른 하얀 반사 지도(0~1, 가장자리 깎음)와 영역. 패널이 없으면 None."""
    m = panel_mask(img)
    if m is None:
        return None
    ys, xs = np.nonzero(m)
    cy, cx = int(round(ys.mean())), int(round(xs.mean()))
    hh, ww = CROP
    refl = img.min(axis=2).astype(np.float32) / 255.0
    pad_r = cv2.copyMakeBorder(refl, hh, hh, ww, ww, cv2.BORDER_CONSTANT, value=0)
    pad_m = cv2.copyMakeBorder(m, hh, hh, ww, ww, cv2.BORDER_CONSTANT, value=0)
    y0, x0 = cy + hh - hh // 2, cx + ww - ww // 2
    r = pad_r[y0:y0 + hh, x0:x0 + ww]
    mm = pad_m[y0:y0 + hh, x0:x0 + ww]
    inner = cv2.erode(mm, np.ones((EDGE, EDGE), np.uint8))
    return Refl(cv2.GaussianBlur(r, (0, 0), BLUR_SIGMA) * inner, inner, (cx, cy))


def orientation(mask):
    """영역의 긴 축 각도(°, 이미지 좌표). 2차 모멘트로 잰다."""
    m = cv2.moments(mask.astype(np.uint8), binaryImage=True)
    return 0.5 * np.degrees(np.arctan2(2.0 * m["mu11"], m["mu20"] - m["mu02"]))


def rotate(arr, deg):
    """자른 그림을 가운데(패널 가운데)를 중심으로 deg° 돌린다."""
    h, w = arr.shape
    M = cv2.getRotationMatrix2D((w / 2.0, h / 2.0), deg, 1.0)
    flag = cv2.INTER_NEAREST if arr.dtype == np.uint8 else cv2.INTER_LINEAR
    return cv2.warpAffine(arr, M, (w, h), flags=flag, borderValue=0)


def rotations(a, b):
    """b를 돌려 볼 각도들. 0°와, 두 영역의 긴 축 각도 차이(±) 둘레 ROT_STEP°마다(차이가 MAX_ROT 안일 때)."""
    out = [0.0]
    d = orientation(a.mask) - orientation(b.mask)
    d = (d + 90.0) % 180.0 - 90.0
    if 1.0 < abs(d) <= MAX_ROT:
        for c in (d, -d):           # 모멘트 각과 회전 방향의 부호는 좌표계마다 달라 양쪽을 본다
            out += [c + k * ROT_STEP for k in range(-2, 3)]
    return out


def compare(a, b):
    """(점수, 윤곽 겹침, 차이 지도, (dy, dx), 돌린 각도°). b를 돌리고(rotations) ±SHIFT px 옮겨, 윤곽이 MIN_IOU 넘게 겹치는
    자리 가운데 차이가 가장 작은 자리. 어느 자리에서도 윤곽이 그만큼 겹치지 않으면(방향이 다르거나 좌우 짝) None.
    2026-12-16 파랑 부메랑이 노랑보다 10~16° 기울어 놓여 겹침이 0.6~0.7이었다. 돌려 맞추면 0.80~0.84였다.
    돌린 반사는 근사다: 조명은 그대로인데 패널만 돈 것이라 반사 모양이 그대로 돌지는 않는다(크게 기울면 점수가 커진다)."""
    best = None
    for ang in rotations(a, b):
        rb0 = b.refl if ang == 0.0 else rotate(b.refl, ang)
        mb0 = b.mask if ang == 0.0 else rotate(b.mask, ang)
        for dy in range(-SHIFT, SHIFT + 1):
            for dx in range(-SHIFT, SHIFT + 1):
                mb = np.roll(np.roll(mb0, dy, 0), dx, 1)
                both = a.mask & mb
                n = int(both.sum())
                if n < MIN_OVERLAP:
                    continue
                iou = n / max(1, int((a.mask | mb).sum()))
                if iou < MIN_IOU:
                    continue
                rb = np.roll(np.roll(rb0, dy, 0), dx, 1)
                d = cv2.blur(np.abs(a.refl - rb) * both, (BOX, BOX))
                s = float(d.max())
                if best is None or s < best[0]:
                    best = (s, iou, d, (dy, dx), float(ang))
    return best


def load_run(folder, leg=LEG):
    """폴더의 leg 구간 사진을 [Frame]으로."""
    folder = Path(folder)
    out = []
    for line in open(folder / "meta.jsonl", encoding="utf-8"):
        rec = json.loads(line)
        if leg is not None and rec.get("leg") != leg:
            continue
        img = cv2.imread(str(folder / rec["file"]))
        if img is None:
            continue
        r = reflection(img)
        if r is not None:
            out.append(Frame(float(rec["offset_mm"]), rec["file"], r))
    return out


def frame_scores(test, refs, keep_map=False):
    """test 사진마다 가장 닮은 정상품 사진과의 점수. refs {이름: [Frame]}. 견줄 것이 없는 사진은 빠진다."""
    out = []
    for f in test:
        best = None
        for name, frames in refs.items():
            near = min(frames, key=lambda g: abs(g.offset - f.offset)) if frames else None
            if near is None or abs(near.offset - f.offset) > OFFSET_TOL:
                continue
            c = compare(f.r, near.r)
            if c is not None and (best is None or c[0] < best[0]):
                best = (c[0], c[1], c[2], name, near.file, c[4])
        if best is not None:
            rec = {"offset_mm": round(f.offset, 2), "file": f.file, "score": round(best[0], 4), "iou": round(best[1], 3),
                   "ref": best[3], "ref_file": best[4], "rot_deg": round(best[5], 1)}
            if keep_map:
                rec["diff"] = best[2]
            out.append(rec)
    return out


def run_score(per):
    return max(p["score"] for p in per) if per else None


def threshold(normal_scores):
    vals = [s for s in normal_scores if s is not None]
    return max(vals) * MARGIN if vals else None


def verdict(score, thr):
    if score is None or thr is None:
        return "no_ref"
    return "ng" if score > thr else "ok"


# ---------- 셀에서 쓰는 판정(2026-12-16 Lee: line2가 앞뒤 촬영 뒤 판정해 불량은 basket_ng로) ----------
# 기준값은 미리 잡아 MODEL에 둔다(python3 panel_judge.py build, 정상품을 하나씩 빼고 견주느라 몇 분 걸림).
# 셀(arm_cmd.py sort loop의 line2)은 Judge.load()로 정상품 사진의 하얀 반사를 한 번 읽어 두고, 패널마다 judge_dir로 판정한다.
MODEL = ROOT / "models" / "panel_judge.json"
MIN_COMPARED = 10        # 견준 사진이 이보다 적으면 모름(앞뒤 촬영이 중간에 멈췄거나 놓인 방향이 다름)
MIN_NORMALS = 3          # 정상품이 이보다 적은 모양은 판정하지 않는다(U는 정상 2개뿐이고 불량품도 없다, 12-16 Lee)
# 부품 표 종류의 모양 이름(parts_table.family) → 판정 모양. NG- 이름은 판정에 쓰지 않는다(모양만 본다)
FAMILY_SHAPE = {"4_tank": "H", "rear": "shield", "boomerang": "boomerang", "u_shape": "U"}


def shape_of(kind):
    """부품 종류 이름 → 판정 모양(H·boomerang·shield·U). 모르면 None."""
    import parts_table
    if not kind:
        return None
    k = kind[3:] if kind.upper().startswith("NG-") else kind
    return FAMILY_SHAPE.get(parts_table.family(k))


def fast_judge(test, refs, thr, min_compared=MIN_COMPARED):
    """evaluate와 판정이 같은 빠른 판정. 사진 점수는 정상품 가운데 가장 닮은 것과의 점수이고 폴더는 사진 점수의 최댓값이라,
    사진마다 벨트 위치가 가까운 정상품부터 견주다 기준값 아래가 하나 나오면 그 사진은 정상으로 넘어가고, 모든 정상품이
    기준값을 넘는 사진이 나오면 바로 불량이다(전부 견주면 패널 하나에 20~25초, 12-16 잼).
    {"verdict" ok·ng·unknown, "score"(넘은 사진 점수 또는 견준 사진 가운데 가장 큰 점수), "thr", "compared", "frames", "frame"}"""
    compared, worst = 0, None
    for f in test:
        cands = []
        for name, frames in refs.items():
            if not frames:
                continue
            near = min(frames, key=lambda g: abs(g.offset - f.offset))
            gap = abs(near.offset - f.offset)
            if gap <= OFFSET_TOL:
                cands.append((gap, name, near))
        cands.sort(key=lambda c: c[0])
        best = None
        for _, name, near in cands:
            c = compare(f.r, near.r)
            if c is None:
                continue
            if best is None or c[0] < best[0]:
                best = (c[0], name, near.file)
            if c[0] <= thr:
                break
        if best is None:
            continue
        compared += 1
        rec = {"file": f.file, "offset_mm": round(f.offset, 2), "score": round(best[0], 4), "ref": best[1],
               "ref_file": best[2]}
        if worst is None or rec["score"] > worst["score"]:
            worst = rec
        if best[0] > thr:
            return {"verdict": "ng", "score": rec["score"], "thr": thr, "compared": compared, "frames": len(test),
                    "frame": rec}
    out = {"verdict": "ok", "score": worst["score"] if worst else None, "thr": thr, "compared": compared,
           "frames": len(test), "frame": worst}
    if compared < min_compared:
        out["verdict"] = "unknown"
        out["why"] = ("정상품과 견준 사진이 %d장뿐이다(%d장 아래. 찍은 사진 %d장, 앞뒤 촬영이 중간에 멈췄거나 놓인 방향·윤곽이 다르다)"
                      % (compared, min_compared, len(test)))
    return out


def _loo_one(key, others, dirs):
    """정상품 하나(key)를 나머지(others)와 견준 폴더 점수. build가 프로세스마다 부른다."""
    runs = {k: load_run(ROOT / dirs[k]) for k in [key] + list(others)}
    return key, run_score(frame_scores(runs[key], {j: runs[j] for j in others}))


def build(lab, out=MODEL, workers=None, log=print):
    """모양마다 정상품을 하나씩 빼고 견준 점수로 기준값을 잡아 out에 쓴다. 정상품끼리 견줄 수 없으면(U) 기준값 None."""
    from concurrent.futures import ProcessPoolExecutor
    model = {"made": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "params": {
        "crop": CROP, "sat_min": SAT_MIN, "white_min": WHITE_MIN, "edge": EDGE, "shift": SHIFT, "box": BOX,
        "offset_tol_mm": OFFSET_TOL, "min_iou": MIN_IOU, "max_rot": MAX_ROT, "margin": MARGIN, "leg": LEG},
        "shapes": {}}
    jobs = []
    for shape in SHAPES:
        # ref가 false인 정상품은 셀 기준에서 뺀다(지금 카메라 자리와 다를 때 등, 이름표에 까닭을 적는다)
        normals = sorted(k for k, e in lab.items() if e.get("use") and not e["ng"] and e.get("shape") == shape
                         and e.get("ref", True))
        dirs = {k: str(folder_of(k, lab[k]).relative_to(ROOT)) for k in normals}
        model["shapes"][shape] = {"normals": dirs, "loo": {}, "threshold": None}
        if len(normals) >= 2:
            jobs += [(shape, k, [j for j in normals if j != k], dirs) for k in normals]
    with ProcessPoolExecutor(workers) as ex:
        futs = [(shape, ex.submit(_loo_one, k, others, dirs)) for shape, k, others, dirs in jobs]
        for shape, fut in futs:
            k, s = fut.result()
            model["shapes"][shape]["loo"][k] = s
    for shape, sh in model["shapes"].items():
        sh["threshold"] = threshold(list(sh["loo"].values()))
        if len(sh["normals"]) < MIN_NORMALS:
            sh["threshold"], sh["why"] = None, "정상품이 %d개뿐이다(%d개 아래)" % (len(sh["normals"]), MIN_NORMALS)
        log("%-9s 정상품 %d개, 빼고 견준 점수 %s → 기준값 %s" % (
            shape, len(sh["normals"]), ", ".join("-" if v is None else "%.3f" % v for v in sh["loo"].values()) or "-",
            "없음(판정 안 함)" if sh["threshold"] is None else "%.3f" % sh["threshold"]))
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(model, ensure_ascii=False, indent=1), encoding="utf-8")
    return model


class Judge:
    """셀에서 쓰는 패널 판정. load()로 기준값과 정상품 하얀 반사를 한 번 읽고, judge_dir(폴더, 모양)로 판정한다."""

    def __init__(self, path=MODEL, min_compared=MIN_COMPARED):
        self.path, self.min_compared = Path(path), min_compared
        self.thr, self.refs, self.dirs, self.made = {}, {}, {}, None

    def load(self, log=None):
        model = json.loads(self.path.read_text(encoding="utf-8"))
        self.made = model.get("made")
        for shape, sh in model["shapes"].items():
            if sh.get("threshold") is None or len(sh["normals"]) < MIN_NORMALS:
                continue
            self.thr[shape] = float(sh["threshold"])
            self.dirs[shape] = {k: (ROOT / d).resolve() for k, d in sh["normals"].items()}
            self.refs[shape] = {k: load_run(ROOT / d) for k, d in sh["normals"].items()}
            if log:
                log("패널 판정 %s: 기준값 %.3f, 정상품 %d개(사진 %d장)" % (
                    shape, self.thr[shape], len(self.refs[shape]), sum(len(v) for v in self.refs[shape].values())))
        return self.path, self.made

    def judge_dir(self, folder, shape):
        """{"verdict" ok·ng·unknown·none, "shape", "score", "thr", "compared", "frames", "why", "sec"}.
        none은 판정하지 않는 모양(정상품끼리 견줄 수 없거나 모르는 모양)이다."""
        t0 = time.monotonic()
        if shape not in self.thr:
            return {"verdict": "none", "shape": shape,
                    "why": "%s는 기준값이 없어 판정하지 않는다" % (shape or "모르는 모양")}
        test = load_run(folder)
        me = Path(folder).resolve()
        refs = {k: v for k, v in self.refs[shape].items() if self.dirs[shape][k] != me}   # 정상품 폴더 자신과는 견주지 않는다
        out = fast_judge(test, refs, self.thr[shape], self.min_compared)
        out.update({"shape": shape, "sec": round(time.monotonic() - t0, 1)})
        return out


def labels(path=SWEEP / "labels.json"):
    return json.load(open(path, encoding="utf-8"))["folders"]


def folder_of(key, entry):
    return SWEEP / entry.get("dir", key)


def evaluate(lab, log=print):
    """모양마다 정상품 하나씩 빼고 기준값을 잡고, 불량품을 판정한다. 결과 사전."""
    runs = {}
    result = {"made": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "params": {
        "crop": CROP, "sat_min": SAT_MIN, "white_min": WHITE_MIN, "edge": EDGE, "shift": SHIFT, "box": BOX,
        "offset_tol_mm": OFFSET_TOL, "min_iou": MIN_IOU, "margin": MARGIN, "leg": LEG}, "shapes": {}}
    for shape in SHAPES:
        keys = [k for k, e in sorted(lab.items()) if e.get("use") and e.get("shape") == shape]
        normals = [k for k in keys if not lab[k]["ng"]]
        ngs = [k for k in keys if lab[k]["ng"]]
        if not keys:
            continue
        for k in keys:
            if k not in runs:
                runs[k] = load_run(folder_of(k, lab[k]))
        sh = {"normals": {}, "ngs": {}}
        loo = []
        for k in normals:
            per = frame_scores(runs[k], {j: runs[j] for j in normals if j != k})
            s = run_score(per)
            loo.append(s)
            sh["normals"][k] = {"color": lab[k]["color"], "frames": len(runs[k]), "compared": len(per), "score": s,
                                "per": per}
        thr = threshold(loo)
        sh["threshold"] = thr
        for k in normals:
            sh["normals"][k]["verdict"] = "ok" if sh["normals"][k]["score"] is not None else "no_ref"
            # 위 기준값에는 이 정상품 자기 점수가 들어 있어 헛경보 0이 처음부터 맞춰진다. 이 정상품을 기준에서 완전히 빼고 다시 잰다
            others = [j for j in normals if j != k]
            thr_k = threshold([run_score(frame_scores(runs[j], {i: runs[i] for i in others if i != j})) for j in others])
            s_k = sh["normals"][k]["score"]           # 이 정상품과 나머지 정상품의 점수(이미 잼)
            sh["normals"][k]["holdout"] = {"threshold": thr_k, "verdict": verdict(s_k, thr_k)}
        for k in ngs:
            per = frame_scores(runs[k], {j: runs[j] for j in normals})
            s = run_score(per)
            sh["ngs"][k] = {"color": lab[k]["color"], "frames": len(runs[k]), "compared": len(per), "score": s,
                            "verdict": verdict(s, thr), "per": per}
        result["shapes"][shape] = sh
        log("%-9s 기준값 %s | 정상(완전히 빼고 판정) %s | 불량 %s" % (
            shape, "-" if thr is None else "%.3f" % thr,
            ", ".join("%s %s→%s" % (k[9:], "기준 없음" if v["score"] is None else "%.3f" % v["score"], v["holdout"]["verdict"])
                      for k, v in sh["normals"].items()),
            ", ".join("%s %s → %s" % (k[9:], "기준 없음" if v["score"] is None else "%.3f" % v["score"], v["verdict"])
                      for k, v in sh["ngs"].items()) or "-"))
    return result, runs


def figures(result, runs, lab, out_dir):
    """과정 그림(원본 → 하얀 반사 → 같은 위치 정상품 → 차이)과 벨트 위치별 점수 그래프."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    made = []
    for shape, sh in result["shapes"].items():
        thr = sh.get("threshold")
        if not any(v["per"] for v in list(sh["normals"].values()) + list(sh["ngs"].values())):
            continue                    # 견줄 수 있던 사진이 없다(U: 정상 1번뿐)
        fig, ax = plt.subplots(figsize=(7, 3.2))
        for k, v in list(sh["normals"].items()) + list(sh["ngs"].items()):
            if not v["per"]:
                continue
            ng = k in sh["ngs"]
            xs = [p["offset_mm"] for p in v["per"]]
            ys = [p["score"] for p in v["per"]]
            ax.plot(xs, ys, "-" if ng else "--", lw=2 if ng else 1, label="%s %s %s" % (
                "NG" if ng else "OK", lab[k]["color"], k[9:]))
        if thr is not None:
            ax.axhline(thr, color="k", lw=1, ls=":", label="threshold %.3f" % thr)
        ax.set_xlabel("belt offset (mm)")
        ax.set_ylabel("reflection diff")
        ax.set_title("%s: score by belt position" % shape)
        ax.legend(fontsize=7, loc="upper left")
        fig.tight_layout()
        p = out_dir / ("panel-judge-%s-score.png" % shape)
        fig.savefig(p, dpi=120)
        plt.close(fig)
        made.append(p)
        # 가장 높은 점수의 불량 사진 하나로 과정 그림
        for k, v in sh["ngs"].items():
            if not v["per"]:
                continue
            top = max(v["per"], key=lambda q: q["score"])
            d_test = folder_of(k, lab[k])
            d_ref = folder_of(top["ref"], lab[top["ref"]])
            img = cv2.imread(str(d_test / top["file"]))
            ref_img = cv2.imread(str(d_ref / top["ref_file"]))
            a, b = reflection(img), reflection(ref_img)
            c = compare(a, b)
            fig, axs = plt.subplots(1, 5, figsize=(15, 3.2))
            axs[0].imshow(cv2.cvtColor(img, cv2.COLOR_BGR2RGB)); axs[0].set_title("NG %s (offset %.1f)" % (k[9:], top["offset_mm"]))
            axs[1].imshow(a.refl, cmap="gray", vmin=0, vmax=1); axs[1].set_title("white reflection (NG)")
            axs[2].imshow(cv2.cvtColor(ref_img, cv2.COLOR_BGR2RGB)); axs[2].set_title("normal %s, same offset" % top["ref"][9:])
            axs[3].imshow(b.refl, cmap="gray", vmin=0, vmax=1); axs[3].set_title("white reflection (normal)")
            axs[4].imshow(c[2], cmap="magma", vmin=0, vmax=max(0.3, float(c[2].max()))); axs[4].set_title("difference (max %.3f)" % c[0])
            for x in axs:
                x.axis("off")
            fig.tight_layout()
            p = out_dir / ("panel-judge-%s-ng-%s.png" % (shape, k[9:]))
            fig.savefig(p, dpi=110)
            plt.close(fig)
            made.append(p)
    return made


SHAPE_KO = {"H": "H", "boomerang": "부메랑", "shield": "방패", "U": "U"}
C_OK, C_NG = "#2a78d6", "#eb6834"      # 정상 파랑·불량 주황(dataviz 기본 팔레트 1·2번, 색약·대비 검사 통과)
INK, INK2, GRID = "#0b0b0b", "#52514e", "#e4e3df"


def presentation(report_path, out_dir, lab=None):
    """발표용 그림 둘. (1) 모양마다 정상·불량 폴더 점수를 기준값으로 나눈 값(기준 = 1), (2) 정상·불량 하얀 반사 비교."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    for fam in ("NanumSquare", "Noto Sans CJK JP", "Noto Sans CJK KR"):
        if any(f.name == fam for f in font_manager.fontManager.ttflist):
            plt.rcParams["font.family"] = fam
            break
    plt.rcParams["axes.unicode_minus"] = False
    lab = lab or labels()
    rep = json.load(open(report_path, encoding="utf-8"))
    out_dir = Path(out_dir)
    made = []

    # (1) 점수 ÷ 기준값. 정상은 그 정상품을 기준에서 완전히 뺀 기준값으로 나눈다(헛경보를 정직하게 보이려고)
    shapes = [s for s in ("shield", "boomerang", "H") if s in rep["shapes"]]
    fig, ax = plt.subplots(figsize=(8.6, 4.6))
    fig.patch.set_facecolor("#fcfcfb"); ax.set_facecolor("#fcfcfb")
    for i, s in enumerate(shapes):
        sh = rep["shapes"][s]
        ok = [v["score"] / v["holdout"]["threshold"] for v in sh["normals"].values()
              if v.get("score") is not None and v.get("holdout", {}).get("threshold")]
        ng = [v["score"] / sh["threshold"] for v in sh["ngs"].values() if v.get("score") is not None and sh.get("threshold")]
        rng = np.random.default_rng(i)
        ax.scatter(i - 0.16 + rng.uniform(-0.06, 0.06, len(ok)), ok, s=70, marker="o", color=C_OK,
                   edgecolor="#fcfcfb", linewidth=2, zorder=3, label="정상품" if i == 0 else None)
        ax.scatter(i + 0.16 + rng.uniform(-0.06, 0.06, len(ng)), ng, s=90, marker="^", color=C_NG,
                   edgecolor="#fcfcfb", linewidth=2, zorder=3, label="불량품" if i == 0 else None)
        if ng:      # 모양마다 한 줄(겹치지 않게): 불량 점들 위에
            txt = "×%.2f" % ng[0] if len(ng) == 1 else "×%.2f~%.2f" % (min(ng), max(ng))
            ax.text(i + 0.16, max(ng) + 0.07, txt, va="bottom", ha="center", fontsize=9, color=INK2)
        fa = sum(1 for x in ok if x > 1.0)
        hit = sum(1 for x in ng if x > 1.0)
        ax.text(i, -0.02, "불량 %d/%d 잡음\n정상 헛경보 %d/%d" % (hit, len(ng), fa, len(ok)), transform=ax.get_xaxis_transform(),
                ha="center", va="top", fontsize=9.5, color=INK2)
    ax.axhline(1.0, color=INK, lw=1.2, ls=(0, (4, 3)), zorder=2)
    ax.text(-0.55, 1.03, "기준 = 1", va="bottom", ha="left", fontsize=10, color=INK)
    ax.set_xticks(range(len(shapes)))
    ax.set_xticklabels([SHAPE_KO[s] for s in shapes], fontsize=12, color=INK)
    ax.tick_params(axis="x", pad=34, length=0)
    ax.set_xlim(-0.6, len(shapes) - 0.4)
    tops = [c.get_offsets()[:, 1].max() for c in ax.collections if len(c.get_offsets())]
    ax.set_ylim(0, max(2.2, (max(tops) if tops else 0) + 0.4))     # 불량 배수 글자가 제목에 닿지 않게
    ax.set_ylabel("정반사 성분 차이 점수 ÷ 기준값", fontsize=11, color=INK2)
    ax.set_title("편향측정 검사: 정상품과 불량품의 정반사 성분 차이 점수 (1을 넘으면 불량)", fontsize=12.5, color=INK, loc="left")
    ax.grid(axis="y", color=GRID, lw=0.8); ax.set_axisbelow(True)
    for sp in ("top", "right", "left"):
        ax.spines[sp].set_visible(False)
    ax.spines["bottom"].set_color(GRID)
    ax.tick_params(axis="y", colors=INK2, length=0)
    ax.legend(loc="upper right", frameon=False, fontsize=10)
    fig.text(0.01, 0.01, "정상품 점수는 그 정상품을 기준에서 빼고 잡은 기준값으로 나눴다. U는 불량품이 없어 뺐다. 보고서 %s"
             % Path(report_path).parent.name, fontsize=8, color=INK2)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    p = out_dir / "panel-judge-summary-scores.png"
    fig.savefig(p, dpi=150, facecolor=fig.get_facecolor())
    plt.close(fig)
    made.append(p)

    # (2) 모양마다 점수가 가장 높은 불량 사진과, 같은 벨트 위치에서 가장 닮은 정상품 사진의 하얀 반사
    rows = []
    for s in shapes:
        sh = rep["shapes"][s]
        cands = [(p["score"], k, p) for k, v in sh["ngs"].items() for p in v["per"]]
        if cands:
            rows.append((s,) + max(cands, key=lambda t: t[0]))
    if rows:
        fig, axs = plt.subplots(len(rows), 5, figsize=(15, 3.0 * len(rows)))
        axs = np.atleast_2d(axs)
        heads = ["정상품 (같은 벨트 위치)", "정상품 정반사 성분", "불량품", "불량품 정반사 성분", "정반사 차이 지도"]
        for r, (s, score, k, pinfo) in enumerate(rows):
            ng_img = cv2.imread(str(folder_of(k, lab[k]) / pinfo["file"]))
            ok_img = cv2.imread(str(folder_of(pinfo["ref"], lab[pinfo["ref"]]) / pinfo["ref_file"]))
            a, b = reflection(ng_img), reflection(ok_img)
            c = compare(a, b)
            b_al = rotate(b.refl, c[4]) if c and c[4] else b.refl
            if c:
                b_al = np.roll(np.roll(b_al, c[3][0], 0), c[3][1], 1)
            ims = [cv2.cvtColor(ok_img, cv2.COLOR_BGR2RGB), b_al, cv2.cvtColor(ng_img, cv2.COLOR_BGR2RGB), a.refl,
                   c[2] if c else np.zeros_like(a.refl)]
            for j, im in enumerate(ims):
                ax = axs[r, j]
                if j in (1, 3):
                    ax.imshow(im, cmap="gray", vmin=0, vmax=1)
                elif j == 4:
                    ax.imshow(im, cmap="magma", vmin=0, vmax=max(0.3, float(im.max())))
                else:
                    ax.imshow(im)
                ax.set_xticks([]); ax.set_yticks([])
                for sp in ax.spines.values():
                    sp.set_visible(False)
                if r == 0:
                    ax.set_title(heads[j], fontsize=11, color=INK)
            axs[r, 0].set_ylabel("%s\n벨트 %+.0f mm" % (SHAPE_KO[s], pinfo["offset_mm"]), fontsize=11, color=INK)
            axs[r, 4].set_xlabel("가장 큰 차이 %.2f (기준 %.2f)" % (score, rep["shapes"][s]["threshold"]), fontsize=10, color=INK2)
        fig.suptitle("편향측정 검사: 같은 벨트 위치의 정상품과 불량품 정반사 성분(최소 채널 영상) 비교", fontsize=13, color=INK, x=0.01, ha="left")
        fig.tight_layout()
        p = out_dir / "panel-judge-summary-reflection.png"
        fig.savefig(p, dpi=120)
        plt.close(fig)
        made.append(p)
    return made


def strip(result):
    """report.json에 넣을 때 차이 지도는 뺀다."""
    out = json.loads(json.dumps(result, default=lambda o: None))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description="line2 패널 불량 판정(하얀 링 반사, 앞뒤 촬영)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    e = sub.add_parser("evaluate", help="이름표대로 기준값을 잡고 불량을 판정해 보고서와 그림을 남긴다")
    e.add_argument("--out", default=None, help="보고서 폴더(기본 runs/panel-judge-<시각>)")
    e.add_argument("--figures", default=str(ROOT / "captures"), help="그림 폴더")
    f = sub.add_parser("figures", help="보고서로 발표용 그림(점수 비교, 하얀 반사 비교)을 그린다")
    f.add_argument("report", nargs="?", default=None, help="report.json(기본: 가장 최근 runs/panel-judge-*)")
    f.add_argument("--out", default=str(ROOT / "captures"))
    j = sub.add_parser("judge", help="폴더 하나를 그 모양의 정상품(이름표)과 견준다")
    j.add_argument("folder")
    j.add_argument("--shape", required=True, choices=SHAPES)
    b = sub.add_parser("build", help="셀에서 쓸 기준값을 잡아 models/panel_judge.json에 쓴다")
    b.add_argument("--out", default=str(MODEL))
    b.add_argument("--workers", type=int, default=None)
    c = sub.add_parser("check", help="셀과 같은 빠른 판정(models/panel_judge.json)으로 폴더들을 판정한다")
    c.add_argument("folders", nargs="+")
    c.add_argument("--shape", choices=SHAPES, default=None, help="없으면 이름표의 모양")
    args = ap.parse_args(argv)
    lab = labels()
    if args.cmd == "build":
        build(lab, args.out, args.workers)
        print("기준값 %s" % args.out)
        return 0
    if args.cmd == "check":
        jd = Judge()
        jd.load(log=print)
        by_dir = {folder_of(k, e).resolve(): e for k, e in lab.items()}
        for folder in args.folders:
            e = by_dir.get(Path(folder).resolve(), {})
            r = jd.judge_dir(folder, args.shape or e.get("shape"))
            print("%s %s%s: %s 점수 %s / 기준 %s, 견준 %s/%s장, %s초 %s" % (
                Path(folder).name, e.get("shape", "?"), "(불량품)" if e.get("ng") else "", r["verdict"],
                r.get("score"), None if r.get("thr") is None else round(r["thr"], 3), r.get("compared"),
                r.get("frames"), r.get("sec"), r.get("why", "")))
        return 0
    if args.cmd == "figures":
        rep = args.report or str(sorted((ROOT / "runs").glob("panel-judge-*/report.json"))[-1])
        for p in presentation(rep, args.out, lab):
            print("그림 %s" % p)
        return 0
    if args.cmd == "evaluate":
        result, runs = evaluate(lab)
        out = Path(args.out) if args.out else ROOT / "runs" / ("panel-judge-" + time.strftime("%Y%m%d-%H%M%S"))
        out.mkdir(parents=True, exist_ok=True)
        (out / "report.json").write_text(json.dumps(strip(result), ensure_ascii=False, indent=1), encoding="utf-8")
        made = figures(result, runs, lab, args.figures)
        print("보고서 %s" % (out / "report.json"))
        for p in made:
            print("그림 %s" % p)
        return 0
    me = Path(args.folder).resolve()
    normals = [k for k, e in lab.items() if e.get("use") and not e["ng"] and e.get("shape") == args.shape
               and folder_of(k, e).resolve() != me]          # 판정할 폴더가 정상품이면 기준에서 뺀다(자기와 견주면 0)
    refs = {k: load_run(folder_of(k, lab[k])) for k in normals}
    loo = [run_score(frame_scores(refs[k], {j: refs[j] for j in normals if j != k})) for k in normals]
    thr = threshold(loo)
    per = frame_scores(load_run(args.folder), refs)
    s = run_score(per)
    print("%s: %s  점수 %s / 기준 %s (견준 사진 %d장)" % (
        Path(args.folder).name, {"ok": "정상", "ng": "불량", "no_ref": "기준 없음(방향·윤곽이 다른 정상품뿐)"}[verdict(s, thr)],
        "-" if s is None else "%.3f" % s, "-" if thr is None else "%.3f" % thr, len(per)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
