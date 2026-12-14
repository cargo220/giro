#!/usr/bin/env python3
# 원기둥(머플러) 이상 탐지를 정상품 바퀴로 배우고 평가한 뒤 models/cylinder_ad.pt를 만든다. 3301(GPU)에서 돌린다.
#
#   python3 train/cylinder_train.py                          # dataset/frames의 모든 부품
#   python3 train/cylinder_train.py --frames ~/giro-data/x   # 다른 폴더(부품 폴더들이 든 곳)
#   python3 train/cylinder_train.py --no-save                # 평가만
#
# 부품 폴더 이름으로 나눈다. NG로 시작하면(NG-M1, NG_M1) 불량품이고 종류는 그 뒤 이름(M1)이다. 불량품은 평가에만 쓴다.
# 평가
#   - 정상 바퀴는 하나씩 떼어(leave-one-turn-out) 나머지 같은 종류 바퀴로 정상 칸을 모아 점수를 낸다.
#   - 헛경보: 떼어 낸 바퀴의 사진이 "다른 바퀴들로 정한 기준값"을 넘는지 센다(자기 점수로 정한 기준값은 쓰지 않는다).
#   - 불량품 바퀴: 같은 종류 정상 바퀴 전부로 모은 정상 칸으로 점수를 낸다.
#   - 합성 찍힘: 떼어 낸 정상 바퀴의 한 장에 반사 띠를 휘거나 끊은 자국을 넣어 잡는지 본다(실물 대신 감도 확인용).
#   - 비교 기준: ring_judge.py의 muffler 방식(같은 원기둥 각도끼리)을 같은 바퀴에 돌린다.
# 기준값 = 떼어 낸 정상 바퀴 사진 점수의 최댓값 × MARGIN (ring_judge.py와 같은 생각).

import argparse
import json
import sys
import time
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import cylinder_ad as ad  # noqa: E402
from cylinder_judge import cylinder_color  # noqa: E402

MODES = ad.MODES + tuple(ad.RATIO_MODES) + ("gap",)   # …r: 바퀴 가운데값으로 나눈 비율, gap: 띠 끊김 규칙(원래 화면 px)
GAP_ADD = 2.0                    # gap 기준값은 정상 최대 × MARGIN과 정상 최대 + GAP_ADD px 가운데 큰 값
# 기준값 여유. 2026-12-14 새 사진에서 정상 바퀴를 JPEG(품질 70, 현장 화면 흉내)로 누르면 self 점수가 기준의 1.11배까지
# 올라 1.15로는 헛경보가 났다. 정상 사진만 보고 1.3으로 올렸다(불량품 점수로 고른 값이 아니다).
MARGIN = 1.3
# 비율 방식(…r) 여유. 흔들기 시험(train/cylinder_robust.py)에서 흐림 σ2~3이면 정상 selfr 점수가 1.3 기준의 1.10~1.15배까지
# 올라, 1.3 × 1.15 ≈ 1.5로 잡았다(정상 사진만 보고 정한 값).
MARGIN_R = 1.5
CORESET_RATIO = 0.1
CORESET_MIN = 1500
# 판정 기본 방식을 고르는 순서. 합성 찍힘 성적이 같으면 앞의 것(학습 사진과 현장 사진 차이에 강한 쪽)을 고른다.
PREFER = ("selfr", "self", "bothr", "both", "selfz", "bothz", "trainz", "train")
SYNTH = (("shift", 3.0), ("shift", 6.0), ("break", 0.0))


def base_type(part):
    for pre in ("NG-", "NG_", "ng-", "ng_"):
        if part.startswith(pre):
            return part[len(pre):].split("_")[0], True
    return part, False


def turn_has_defect(frames):
    return any((fr.get("label") or {}).get("kind") not in (None, "none") for fr in frames)


# ---------------------------------------------------------------- 합성 찍힘

def add_synthetic_dent(rgb, box, rng, kind="shift", amp=3.0):
    """원기둥 반사 띠 위 한 곳에 찍힘 비슷한 자국을 넣는다. (새 그림, (x, y) 자리).
    shift: 띠가 둘레 방향으로 amp px 휜다. break: 띠가 끊겨 그 자리가 몸통 색이 된다.
    실제 1 mm 찍힘은 벽 기울기 약 14°라 띠가 수 px 넘게 튀거나 끊길 것으로 본다(실물 NG-M1으로 확인할 것)."""
    x, y, w, h, _ = box
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    sat = np.zeros(hsv.shape[:2], bool)
    sat[y:y + h, x:x + w] = hsv[y:y + h, x:x + w, 1] >= 90          # 원기둥 색
    above = np.zeros_like(sat)
    below = np.zeros_like(sat)
    for d in range(2, 10):                                           # 위아래 2~9 px 안에 원기둥 색이 있어야 띠
        above[d:] |= sat[:-d]
        below[:-d] |= sat[d:]
    v = hsv[..., 2]
    cand = above & below & ~sat
    cand[:y] = cand[y + h:] = False
    cand[:, :x] = cand[:, x + w:] = False
    streak = cand & (v >= np.percentile(v[sat], 90)) if sat.any() else cand
    filled = sat | cand
    # 반사 띠 = 원기둥 안 밝은 덩어리 가운데 가장 큰 것(스테이션 가장자리 같은 작은 밝은 곳은 뺀다)
    n, lab, st, _ = cv2.connectedComponentsWithStats(streak.astype(np.uint8), connectivity=8)
    if n >= 2:
        k = 1 + int(np.argmax(st[1:, 4]))
        ys, xs = np.nonzero(lab == k)
        x_lo, x_hi = np.percentile(xs, 20), np.percentile(xs, 80)
        keep = (xs >= x_lo) & (xs <= x_hi)
        ys, xs = ys[keep], xs[keep]
    else:
        ys, xs = np.array([], int), np.array([], int)
    if len(xs) == 0:
        py, px = y + h // 2, x + w // 2
    else:
        k = rng.integers(len(xs))
        py, px = int(ys[k]), int(xs[k])
    out = rgb.astype(np.float32).copy()
    ax, ay = 9.0, 6.0                       # 축 방향 약 11 mm, 둘레 약 8 mm(1.65 px/mm)
    yy, xx = np.mgrid[0:rgb.shape[0], 0:rgb.shape[1]].astype(np.float32)
    g = np.exp(-(((xx - px) / ax) ** 2 + ((yy - py) / ay) ** 2)).astype(np.float32)
    if kind == "shift":
        out = cv2.remap(out, xx, (yy + amp * g).astype(np.float32), cv2.INTER_LINEAR,
                        borderMode=cv2.BORDER_REFLECT)
    else:
        col = np.median(rgb[filled & ~streak], 0) if (filled & ~streak).any() else np.array([0, 0, 0])
        a = np.clip(g * 1.3, 0, 1)[..., None]
        out = out * (1 - a) + col[None, None].astype(np.float32) * a
    return np.clip(out, 0, 255).astype(np.uint8), (int(px), int(py))


# ---------------------------------------------------------------- ring_judge 비교 기준

def jpeg_roundtrip(rgb, q):
    ok, buf = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, q])
    return cv2.cvtColor(cv2.imdecode(buf, cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB)


def mask_outside(rgb, box, pad=6):
    x, y, w, h, _ = box
    m = np.zeros_like(rgb)
    ys, xs = slice(max(y - pad, 0), y + h + pad), slice(max(x - pad, 0), x + w + pad)
    m[ys, xs] = rgb[ys, xs]
    return m


def ring_scores(frames):
    """ring_judge.py muffler 방식. 화면 전체와 원기둥 둘레만 남긴 것 두 가지. 사진마다 꺾임(px) 또는 None."""
    import ring_judge as rj
    out = {}
    for name, ims in (("full", [fr["rgb"] for fr in frames]),
                      ("crop", [mask_outside(fr["rgb"], fr["box"]) for fr in frames])):
        try:
            sc = rj.angle_scores(ims)
        except Exception as e:  # 원을 못 맞추는 경우 등
            sc = None
            print("  ring_judge(%s) 실패: %s" % (name, e))
        out[name] = None if sc is None else [None if s is None else float(s["kink"]) for s in sc]
    return out


# ---------------------------------------------------------------- 평가

class Turn:
    def __init__(self, part, idx, frames, backbone, device, cfg):
        self.part, self.idx = part, idx
        self.type, ng = base_type(part)
        self.ng = ng or turn_has_defect(frames)
        self.frames, self.crops, self.shapes, self.dropped = ad.prepare(frames, cfg)
        self.angles = [fr["angle"] for fr in self.frames]
        self.feat = ad.features(backbone, self.crops, device) if self.crops else None

    @property
    def key(self):
        return "%s#%d" % (self.part, self.idx)

    def patches(self):
        m = torch.from_numpy(ad.grow_masks(self.shapes, (1, 1)))
        return self.feat.permute(0, 2, 3, 1)[m]


def build_bank(turns, device):
    if not turns:
        return None
    x = torch.cat([t.patches() for t in turns])
    return ad.coreset(x, max(CORESET_MIN, int(len(x) * CORESET_RATIO)), device)


DEVICE = "cpu"


def score_turn(feat, angles, shapes, cfg, bank, crops):
    maps, inner = ad.score_maps(feat, angles, shapes, cfg, bank, device=DEVICE)
    res = {}
    for m, mp in maps.items():
        v, where = ad.frame_scores(mp, inner)
        res[m] = {"scores": [float(a) for a in v], "where": where}
    for rm, base in ad.RATIO_MODES.items():
        if base in res:
            res[rm] = {"scores": [float(a) for a in ad.turn_ratio(res[base]["scores"])], "where": res[base]["where"]}
    g, _ = ad.streak_gap(crops, shapes, cfg)
    res["gap"] = {"scores": [float(a) for a in g], "where": None}
    return res, maps


def main(argv=None):
    ap = argparse.ArgumentParser(description="원기둥 이상 탐지 학습·평가")
    ap.add_argument("--frames", nargs="+", default=[str(ROOT / "dataset" / "frames")], help="부품 폴더들이 든 폴더")
    ap.add_argument("--parts", nargs="*", help="이 부품만(폴더 이름)")
    ap.add_argument("--camera", default="cam1", help="config/cylinder.json의 카메라 이름")
    ap.add_argument("--out", default=None, help="결과 폴더(기본 runs/cylinder-<시각>)")
    ap.add_argument("--model", default=str(ad.MODEL_PATH), help="저장할 모델 파일")
    ap.add_argument("--no-save", action="store_true", help="모델을 저장하지 않는다")
    ap.add_argument("--no-ring", action="store_true", help="ring_judge 비교를 건너뛴다")
    ap.add_argument("--synth", type=int, default=3, help="떼어 낸 정상 바퀴마다 합성 찍힘을 넣을 장 수")
    ap.add_argument("--min-frames", type=int, default=12, help="이보다 사진이 적은 바퀴는 뺀다")
    ap.add_argument("--jpeg", type=int, default=70, help="정상 바퀴를 이 품질로 JPEG 압축해 헛경보를 본다(현장 화면 흉내, 0이면 끔)")
    args = ap.parse_args(argv)

    global DEVICE
    device = DEVICE = "cuda" if torch.cuda.is_available() else "cpu"
    torch.set_grad_enabled(False)
    cfg = ad.load_config(args.camera)
    out = Path(args.out) if args.out else ROOT / "runs" / time.strftime("cylinder-%Y%m%d-%H%M%S")
    (out / "heat").mkdir(parents=True, exist_ok=True)
    print("장치 %s, 결과 %s, 설정 %s" % (device, out, cfg))
    backbone = ad.Backbone().to(device)

    turns = []
    for root in args.frames:
        for pdir in sorted(Path(root).expanduser().iterdir()):
            if not pdir.is_dir() or (args.parts and pdir.name not in args.parts):
                continue
            for k, frames in enumerate(ad.read_dataset_dir(pdir)):
                if len(frames) < args.min_frames:
                    print("  %s 바퀴 %d: %d장뿐이라 뺀다" % (pdir.name, k, len(frames)))
                    continue
                t = Turn(pdir.name, k, frames, backbone, device, cfg)
                if t.feat is None or len(t.frames) < args.min_frames:
                    print("  %s 바퀴 %d: 원기둥을 찾은 장이 모자라 뺀다 (뺀 것 %s)" % (pdir.name, k, t.dropped[:3]))
                    continue
                turns.append(t)
                print("  %-8s 바퀴 %d: %d장 (뺀 것 %d%s)" % (
                    t.part, k, len(t.frames), len(t.dropped),
                    "" if not t.dropped else ": " + "; ".join("%s %s" % d for d in t.dropped)))
    normal = defaultdict(list)
    for t in turns:
        if not t.ng:
            normal[t.type].append(t)
    if not normal:
        raise SystemExit("정상 바퀴가 없다")
    for t in turns:
        t.health = ad.turn_health(t.frames, t.crops, t.shapes, cfg)
    href = {T: ad.health_ref([t.health for t in ts]) for T, ts in normal.items()}
    href["_all"] = ad.health_ref([t.health for ts in normal.values() for t in ts])

    report = {"device": device, "cfg": cfg, "params": ad.params(), "margin": MARGIN, "margin_ratio": MARGIN_R,
              "turns": {}, "thresholds": {}, "synthetic": [], "ng": {}, "false_alarm": {}, "health_ref": href,
              "health": {t.key: {"value": t.health, "check": ad.health_check(t.health, href.get(t.type) or href["_all"])}
                         for t in turns}}
    rng = np.random.default_rng(0)
    inset = cfg["inset"]

    # 1. 정상 바퀴 떼어 내기 + 합성 찍힘
    held, synth_rows, jpeg_held = {}, [], {}
    for T, ts in normal.items():
        for t in ts:
            rest = [u for u in ts if u is not t]
            bank = build_bank(rest, device)
            res, maps = score_turn(t.feat, t.angles, t.shapes, cfg, bank, t.crops)
            held[t.key] = res
            report["turns"][t.key] = {"type": T, "bank_turns": [u.key for u in rest],
                                      "frames": [fr["name"] for fr in t.frames],
                                      "angles": [round(a, 1) for a in t.angles], "dropped": t.dropped,
                                      **{m: r["scores"] for m, r in res.items()}}
            for m in ("selfz", "bothz"):
                if m in res:
                    i = int(np.argmax(res[m]["scores"]))
                    ad.heat_png(out / "heat" / ("normal_%s_%s_worst_f%d.png" % (t.key.replace("#", "_t"), m, i)),
                             t.crops[i], maps[m][i], t.shapes[i], inset)
            if not args.no_ring:
                report["turns"][t.key]["ring"] = ring_scores(t.frames)
            if args.jpeg:
                jf = [dict(fr, rgb=jpeg_roundtrip(fr["rgb"], args.jpeg)) for fr in t.frames]
                jk, jc, jb, _ = ad.prepare(jf, cfg)
                if len(jk) == len(t.frames):
                    rj, _ = score_turn(ad.features(backbone, jc, device), [fr["angle"] for fr in jk], jb, cfg, bank, jc)
                    jpeg_held[t.key] = rj
            picks = rng.choice(len(t.frames), size=min(args.synth, len(t.frames)), replace=False)
            for i in picks:
                for kind, amp in SYNTH:
                    rgb, at = add_synthetic_dent(t.frames[i]["rgb"], t.frames[i]["box"], rng, kind, amp)
                    img = ad.crop(rgb, t.frames[i]["box"], cfg)[0]
                    f2 = t.feat.clone()
                    f2[i] = ad.features(backbone, [img], device)[0]
                    c2 = list(t.crops)
                    c2[i] = img
                    r2, m2 = score_turn(f2, t.angles, t.shapes, cfg, bank, c2)
                    row = {"turn": t.key, "type": T, "frame": int(i), "kind": kind, "amp": amp, "at": at}
                    for m in r2:
                        sc = r2[m]["scores"]
                        row[m] = {"frame": sc[i], "turn_max": max(sc), "top_is_synth": int(np.argmax(sc)) == int(i)}
                    synth_rows.append(row)
                    tag = "%s%d" % (kind, amp)
                    hm = "bothz" if "bothz" in m2 else "selfz"
                    ad.heat_png(out / "heat" / ("synth_%s_f%d_%s_%s.png" % (t.key.replace("#", "_t"), i, tag, hm)),
                             img, m2[hm][i], t.shapes[i], inset)

    # 2. 기준값: 종류·방식마다 떼어 낸 정상 바퀴 사진 점수의 최댓값 × MARGIN. 헛경보는 그 바퀴를 뺀 나머지로 정한 기준값으로.
    def thr_from(keys, mode):
        vals = [s for k in keys for s in (held[k].get(mode) or {}).get("scores", [])]
        if not vals:
            return None
        if mode == "gap":
            return max(max(vals) * MARGIN, max(vals) + GAP_ADD)
        return max(vals) * (MARGIN_R if mode in ad.RATIO_MODES else MARGIN)

    all_keys = list(held)
    thresholds = {}
    for T, ts in normal.items():
        keys = [t.key for t in ts]
        thresholds[T] = {m: thr_from(keys, m) for m in MODES}
        for t in ts:
            others = [k for k in keys if k != t.key]
            fa = {}
            for m in MODES:
                if m not in held[t.key]:
                    continue
                thr = thr_from(others, m)
                src = "같은 종류"
                if thr is None and (m.startswith("self") or m == "gap"):     # self 계열·gap은 종류와 상관없이 견줄 수 있다
                    thr, src = thr_from([k for k in all_keys if k != t.key], m), "모든 종류"
                sc = held[t.key][m]["scores"]
                fa[m] = None if thr is None else {"thr": thr, "src": src, "over": int(sum(s > thr for s in sc)),
                                                  "n": len(sc), "turn_ng": bool(max(sc) > thr)}
            report["false_alarm"][t.key] = fa
    thresholds["_any"] = {m: thr_from(all_keys, m) for m in ("self", "selfz", "selfr", "gap")}
    report["thresholds"] = thresholds
    report["jpeg"] = {"quality": args.jpeg, "turns": {}}
    for k, rj in jpeg_held.items():
        T = report["turns"][k]["type"]
        row = {}
        for m, r in rj.items():
            thr = thresholds[T].get(m) if thresholds[T].get(m) is not None else thresholds["_any"].get(m)
            if thr is not None:
                row[m] = {"over": int(sum(v > thr for v in r["scores"])), "n": len(r["scores"]),
                          "max_ratio": max(r["scores"]) / thr}
        report["jpeg"]["turns"][k] = row

    # 3. 합성 찍힘: 그 종류 기준값으로 잡았는지
    for row in synth_rows:
        th = thresholds[row["type"]]
        for m in MODES:
            if m in row:
                thr = th.get(m) if th.get(m) is not None else thresholds["_any"].get(m)
                row[m]["hit"] = None if thr is None else bool(row[m]["frame"] > thr)
    report["synthetic"] = synth_rows

    # 4. 불량품 바퀴
    banks = {T: build_bank(ts, device) for T, ts in normal.items()}
    for t in turns:
        if not t.ng:
            continue
        res, maps = score_turn(t.feat, t.angles, t.shapes, cfg, banks.get(t.type), t.crops)
        th = thresholds.get(t.type, {})
        entry = {"type": t.type, "frames": [fr["name"] for fr in t.frames],
                 "angles": [round(a, 1) for a in t.angles], "dropped": t.dropped}
        for m, r in res.items():
            thr = th.get(m) if th.get(m) is not None else thresholds["_any"].get(m)
            sc = r["scores"]
            entry[m] = {"scores": sc, "thr": thr, "over": None if thr is None else [i for i, s in enumerate(sc) if s > thr],
                        "turn_ng": None if thr is None else bool(max(sc) > thr)}
            if m in ("selfz", "bothz", "train"):
                for rank, i in enumerate(np.argsort(sc)[::-1][:3]):
                    ad.heat_png(out / "heat" / ("ng_%s_%s_top%d_f%d.png" % (t.key.replace("#", "_t"), m, rank, i)),
                             t.crops[i], maps[m][i], t.shapes[i], inset)
        if not args.no_ring:
            entry["ring"] = ring_scores(t.frames)
        report["ng"][t.key] = entry

    # 5. 기본 방식: 헛경보 0인 방식 가운데 합성 찍힘을 가장 많이 잡은 것
    def fa_total(m):
        v = [fa[m]["over"] for fa in report["false_alarm"].values() if fa.get(m)]
        return sum(v) if v else None

    def synth_hits(m):
        return sum(1 for r in synth_rows if m in r and r[m].get("hit"))
    cand = [m for m in PREFER if fa_total(m) == 0]     # gap(규칙)은 비교 기준이라 기본 방식 후보에서 뺀다
    default_mode = max(cand, key=lambda m: (synth_hits(m), -PREFER.index(m))) if cand else "selfz"
    report["default_mode"] = default_mode
    report["mode_summary"] = {m: {"false_alarm": fa_total(m), "synth_hits": synth_hits(m),
                                  "synth_n": sum(1 for r in synth_rows if m in r)} for m in MODES}

    colors = {}
    for T, ts in normal.items():
        cs = [cylinder_color(t.frames) for t in ts]
        cs = [c for c in cs if c is not None]
        if cs:
            colors[T] = [float(v) for v in np.median(np.array(cs), 0)]
    report["colors"] = colors
    (out / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8")
    md = summary_md(report)
    (out / "report.md").write_text(md, encoding="utf-8")
    print(md)
    if not args.no_save:
        info = {"made": time.strftime("%Y-%m-%d %H:%M:%S"), "camera": args.camera,
                "turns": {T: [t.key for t in ts] for T, ts in normal.items()},
                "frames_root": args.frames, "report": str(out / "report.json")}
        ad.save_model(args.model, {T: b for T, b in banks.items() if b is not None}, thresholds, cfg, info,
                      default_mode, colors, href)
        print("모델 저장: %s (기본 방식 %s)" % (args.model, default_mode))
    return 0


def fmt(v, f="%.2f"):
    return "-" if v is None else (f % v)


def summary_md(rep):
    L = ["# 원기둥 이상 탐지 평가", "",
         "여유 MARGIN %.2f(비율 방식 %.2f). train·self·both는 칸 특징 거리, …z는 같은 바퀴 같은 자리로 정규화한 값, "
         "…r은 사진 점수를 바퀴 가운데값으로 나눈 비율. 기본 방식 **%s**." % (
             rep["margin"], rep.get("margin_ratio", rep["margin"]), rep.get("default_mode")), ""]
    if rep.get("health"):
        L += ["## 화면 상태(기준: 종류별 정상 바퀴 가운데값)", "",
              "| 바퀴 | 상태 | 밝기 비 | 선명도 비 | 자리 이동 px | 띠 이동 px | 띠 기울기 ° | 상자 가로·세로 비 |",
              "| --- | --- | --- | --- | --- | --- | --- | --- |"]
        for k, h in rep["health"].items():
            c = h["check"]
            L.append("| %s | %s | %s | %s | %s | %s | %s | %s / %s |" % (
                k, c["status"], fmt(c.get("bright_ratio")), fmt(c.get("sharp_ratio")), fmt(c.get("move_px"), "%.1f"),
                fmt(c.get("band_px"), "%+.1f"), fmt(c.get("tilt_deg"), "%+.1f"), fmt(c.get("size_w_ratio")),
                fmt(c.get("size_h_ratio"))))
        L.append("")
    L += ["## 방식별 요약", "", "| 방식 | 정상 헛경보(장) | 합성 찍힘 잡음 |", "| --- | --- | --- |"]
    for m, s in rep.get("mode_summary", {}).items():
        L.append("| %s | %s | %d/%d |" % (m, fmt(s["false_alarm"], "%d"), s["synth_hits"], s["synth_n"]))
    L += ["", "## 기준값(종류·방식)", "", "| 종류 | " + " | ".join(MODES) + " |", "| --- " * (len(MODES) + 1) + "|"]
    for T, th in rep["thresholds"].items():
        L.append("| %s | %s |" % (T, " | ".join(fmt(th.get(m)) for m in MODES)))
    L += ["", "## 정상 바퀴(떼어 내 평가): 사진 점수 최대 / 가운데, 헛경보(다른 바퀴로 정한 기준값)", "",
          "| 바퀴 | 장 | " + " | ".join(MODES) + " | ring full 최대 | ring crop 최대 |",
          "| --- " * (len(MODES) + 4) + "|"]
    for k, t in rep["turns"].items():
        fa = rep["false_alarm"].get(k, {})
        cells = []
        for m in MODES:
            s = t.get(m)
            f = fa.get(m)
            cells.append("-" if not s else "%.2f / %.2f%s" % (max(s), float(np.median(s)),
                                                             "" if not f else ", 헛 %d (기준 %.2f)" % (f["over"], f["thr"])))
        ring = t.get("ring") or {}

        def rmax(n):
            v = [x for x in (ring.get(n) or []) if x is not None]
            return "-" if not v else "%.1f" % max(v)
        L.append("| %s | %d | %s | %s | %s |" % (k, len(t["frames"]), " | ".join(cells), rmax("full"), rmax("crop")))
    if rep["ng"]:
        L += ["", "## 불량품 바퀴", ""]
        for k, e in rep["ng"].items():
            L.append("### %s (%d장, 뺀 것 %d)" % (k, len(e["frames"]), len(e["dropped"])))
            for m in MODES:
                if m not in e:
                    continue
                s = e[m]["scores"]
                order = np.argsort(s)[::-1][:4]
                L.append("- %s: 바퀴 판정 **%s**, 기준 %s, 최대 %.2f, 가운데 %.2f, 넘은 장 %s, 높은 장 %s" % (
                    m, {True: "불량", False: "정상", None: "-"}[e[m]["turn_ng"]], fmt(e[m]["thr"]), max(s),
                    float(np.median(s)), e[m]["over"],
                    ", ".join("%s(%.0f°) %.2f" % (e["frames"][i], e["angles"][i], s[i]) for i in order)))
            ring = e.get("ring") or {}
            for n in ("full", "crop"):
                vv = [x for x in (ring.get(n) or []) if x is not None]
                if vv:
                    L.append("- ring %s: 최대 꺾임 %.1f px, 가운데 %.1f" % (n, max(vv), float(np.median(vv))))
    if rep.get("jpeg", {}).get("turns"):
        L += ["", "## 정상 바퀴를 JPEG(품질 %d)로 눌렀을 때 헛경보(장) — 현장 화면은 보드가 JPEG로 보낸다" % rep["jpeg"]["quality"], "",
              "| 바퀴 | " + " | ".join(MODES) + " |", "| --- " * (len(MODES) + 1) + "|"]
        for k, row in rep["jpeg"]["turns"].items():
            L.append("| %s | %s |" % (k, " | ".join("-" if m not in row else "%d/%d (최대 %.2f배)" % (
                row[m]["over"], row[m]["n"], row[m]["max_ratio"]) for m in MODES)))
    if rep["synthetic"]:
        L += ["", "## 합성 찍힘(실물 아님, 감도 확인): 잡은 수 / 넣은 수", "",
              "| 종류 | 자국 | " + " | ".join(MODES) + " |", "| --- " * (len(MODES) + 2) + "|"]
        groups = defaultdict(list)
        for r in rep["synthetic"]:
            groups[(r["type"], r["kind"] if r["kind"] == "break" else "shift %.0fpx" % r["amp"])].append(r)
        for (T, kind), rows in sorted(groups.items()):
            def hits(m):
                h = [r[m].get("hit") for r in rows if m in r and r[m].get("hit") is not None]
                return "-" if not h else "%d/%d" % (sum(h), len(h))
            L.append("| %s | %s | %s |" % (T, kind, " | ".join(hits(m) for m in MODES)))
    return "\n".join(L) + "\n"


if __name__ == "__main__":
    sys.exit(main())
