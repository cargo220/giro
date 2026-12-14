#!/usr/bin/env python3
# 원기둥 판정이 조명·카메라가 조금 바뀔 때 얼마나 흔들리는지 잰다. 3301(GPU)에서 돌린다.
#
#   python3 train/cylinder_robust.py                                   # dataset/frames + models/cylinder_ad.pt
#   python3 train/cylinder_robust.py --real ~/giro-data/discarded-1812-frames   # 옛 조명·카메라 사진도 넣어 본다
#   python3 train/cylinder_robust.py --modes self selfr --quick         # 흔들기 종류를 줄여 빨리
#
# 사진에 흔들기를 넣고 판정을 다시 돌려, 정상 헛경보와 NG-M1 검출이 어디서 무너지는지 표로 낸다.
#   shift    화면 전체를 dx, dy px 옮긴다(cam1을 다시 달아 밀린 것)
#   gain     밝기를 곱한다(조명 세기 변화). 255에서 잘린다
#   band     원기둥 몸통 안쪽 그림만 위아래로 옮긴다(위 조명이 움직여 반사 띠가 옮겨 간 것). 가장자리는 덜 옮긴다
#   tilt     원기둥 몸통 안쪽 그림을 축 방향으로 기울인다(조명이 휘어 띠가 기운 것)
#   blur     가우스 흐림(초점·흔들림)
#   jgain    한 바퀴 안에서 장마다 밝기가 ±값 안에서 무작위로 바뀐다(깜빡임, 바퀴 도중 조명 변화)
#   jshift   한 바퀴 안에서 장마다 화면이 ±값 px 안에서 무작위로 밀린다(진동)
# 바퀴 전체에 고르게 생긴 변화(shift, gain, band, tilt, blur)와 바퀴 도중 변화(jgain, jshift)를 나눠 본다.
# 기준값은 모델의 값(학습 때 정상 바퀴 최대 × 여유)이고, 비율 방식(…r)의 기준값은 흔들기 없는 정상 바퀴에서 같은 식으로 잡는다.

import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "train"))
import cylinder_ad as ad  # noqa: E402
from cylinder_train import MARGIN, MARGIN_R, base_type, turn_has_defect  # noqa: E402


def perturbations(level="basic"):
    """basic: 현장에서 흔히 생길 범위. wide: 어디서 무너지는지 찾는 넓은 범위."""
    P = [("none", {})]
    if level == "basic":
        for d in (2, 4, 8):
            for dx, dy in ((d, 0), (-d, 0), (0, d), (0, -d)):
                P.append(("shift", {"dx": dx, "dy": dy}))
        P += [("rot", {"deg": d}) for d in (1.0, -1.0, 2.0, -2.0)]
        P += [("scale", {"s": s}) for s in (0.95, 1.05)]
        P += [("gain", {"g": g}) for g in (0.8, 0.9, 1.1, 1.2)]
        P += [("band", {"d": d}) for d in (2, 4, -2, -4)]
        P += [("tilt", {"deg": t}) for t in (2.0, -2.0, 4.0, -4.0)]
        P += [("blur", {"sigma": 1.0})]
        P += [("jgain", {"a": a}) for a in (0.05, 0.10)]
        P += [("jshift", {"a": a}) for a in (1, 2)]
    else:
        P += [("rot", {"deg": d}) for d in (4.0, -4.0, 8.0)]
        P += [("scale", {"s": s}) for s in (0.85, 0.9, 1.1, 1.2)]
        P += [("gain", {"g": g}) for g in (0.4, 0.5, 0.6, 0.7, 1.3, 1.5, 2.0)]
        P += [("band", {"d": d}) for d in (6, 8, 12, -6, -8, -12)]
        P += [("tilt", {"deg": t}) for t in (6.0, -6.0, 10.0, -10.0)]
        P += [("blur", {"sigma": s}) for s in (1.5, 2.0, 3.0)]
        P += [("noise", {"sigma": s}) for s in (3.0, 6.0, 10.0)]
        P += [("jgain", {"a": a}) for a in (0.2, 0.3)]
        P += [("jshift", {"a": a}) for a in (3, 4, 6)]
    return P


def label(kind, p):
    if kind == "shift":
        return "이동 dx%+d dy%+d" % (p["dx"], p["dy"])
    if kind == "gain":
        return "밝기 ×%.1f" % p["g"]
    if kind == "band":
        return "띠 이동 %+d px" % p["d"]
    if kind == "tilt":
        return "띠 기울기 %+.0f°" % p["deg"]
    if kind == "blur":
        return "흐림 σ%.1f" % p["sigma"]
    if kind == "rot":
        return "회전 %+.0f°" % p["deg"]
    if kind == "scale":
        return "크기 ×%.2f" % p["s"]
    if kind == "noise":
        return "잡음 σ%.0f" % p["sigma"]
    if kind == "jgain":
        return "장마다 밝기 ±%d%%" % round(p["a"] * 100)
    if kind == "jshift":
        return "장마다 이동 ±%d px" % p["a"]
    return "그대로"


def shift_img(rgb, dx, dy):
    M = np.float32([[1, 0, dx], [0, 1, dy]])
    return cv2.warpAffine(rgb, M, (rgb.shape[1], rgb.shape[0]), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)


def body_warp(rgb, cfg, dy_of_x):
    """원기둥 몸통 안쪽만 위아래로 옮긴다. dy_of_x(x 배열) → 옮길 px. 가장자리 8 px 안에서는 0으로 줄인다."""
    r = ad.find_cylinder(rgb, cfg, with_mask=True)
    if r is None:
        return rgb
    _, blob = r
    w = cv2.distanceTransform(blob.astype(np.uint8), cv2.DIST_L2, 5)
    w = np.clip(w / 8.0, 0, 1).astype(np.float32)
    yy, xx = np.mgrid[0:rgb.shape[0], 0:rgb.shape[1]].astype(np.float32)
    mapy = yy - dy_of_x(xx) * w
    return cv2.remap(rgb, xx, mapy.astype(np.float32), cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)


def apply(frames, kind, p, cfg, rng):
    out = []
    for fr in frames:
        rgb = fr["rgb"]
        if kind == "shift":
            rgb = shift_img(rgb, p["dx"], p["dy"])
        elif kind == "gain":
            rgb = np.clip(rgb.astype(np.float32) * p["g"], 0, 255).astype(np.uint8)
        elif kind == "band":
            rgb = body_warp(rgb, cfg, lambda x: np.float32(p["d"]))
        elif kind == "tilt":
            box = ad.find_cylinder(rgb, cfg)
            cx = box[0] + box[2] / 2.0 if box else rgb.shape[1] / 2.0
            k = float(np.tan(np.radians(p["deg"])))
            rgb = body_warp(rgb, cfg, lambda x: (x - cx) * k)
        elif kind == "blur":
            rgb = cv2.GaussianBlur(rgb, (0, 0), p["sigma"])
        elif kind in ("rot", "scale"):
            # 카메라를 다시 달 때의 기울어짐·거리 변화. 원기둥(화면 위쪽) 가운데를 축으로 돌리고 키운다
            box = ad.find_cylinder(fr["rgb"], cfg)
            c = (box[0] + box[2] / 2.0, box[1] + box[3] / 2.0) if box else (rgb.shape[1] / 2.0, rgb.shape[0] / 2.0)
            M = cv2.getRotationMatrix2D(c, p.get("deg", 0.0), p.get("s", 1.0))
            rgb = cv2.warpAffine(rgb, M, (rgb.shape[1], rgb.shape[0]), flags=cv2.INTER_LINEAR,
                                 borderMode=cv2.BORDER_REPLICATE)
        elif kind == "noise":
            rgb = np.clip(rgb.astype(np.float32) + rng.normal(0, p["sigma"], rgb.shape), 0, 255).astype(np.uint8)
        elif kind == "jgain":
            g = 1.0 + rng.uniform(-p["a"], p["a"])
            rgb = np.clip(rgb.astype(np.float32) * g, 0, 255).astype(np.uint8)
        elif kind == "jshift":
            rgb = shift_img(rgb, rng.uniform(-p["a"], p["a"]), rng.uniform(-p["a"], p["a"]))
        out.append(dict(fr, rgb=rgb))
    return out


def score(frames, cfg, backbone, device, bank, base_modes):
    keep, crops, shapes, dropped = ad.prepare(frames, cfg)
    if len(keep) < 8:
        return None, len(dropped)
    feat = ad.features(backbone, crops, device)
    maps, inner = ad.score_maps(feat, [f["angle"] for f in keep], shapes, cfg, bank, modes=base_modes, device=device)
    res = {}
    for m, mp in maps.items():
        v, _ = ad.frame_scores(mp, inner)
        res[m] = np.asarray(v, float)
    for rm, b in ad.RATIO_MODES.items():
        if b in res:
            res[rm] = ad.turn_ratio(res[b])
    res["_names"] = [f["name"] for f in keep]
    res["_health"] = ad.turn_health(keep, crops, shapes, cfg)
    return res, len(dropped)


def main(argv=None):
    ap = argparse.ArgumentParser(description="원기둥 판정의 조명·카메라 흔들림 영향 재기")
    ap.add_argument("--frames", default=str(ROOT / "dataset" / "frames"))
    ap.add_argument("--model", default=str(ad.MODEL_PATH))
    ap.add_argument("--real", nargs="*", default=[], help="다른 조명·카메라로 찍은 정상 부품 폴더들이 든 폴더(그대로 판정)")
    # both·bothr은 정상품 모음에 그 바퀴 자신이 들어 있어(모델은 모든 정상 바퀴로 만든다) 여기서는 재지 않는다
    ap.add_argument("--modes", nargs="+", default=["self", "selfr"])
    ap.add_argument("--level", choices=("basic", "wide"), default="basic")
    ap.add_argument("--out", default=None)
    args = ap.parse_args(argv)

    device = "cuda" if torch.cuda.is_available() else "cpu"
    torch.set_grad_enabled(False)
    model = ad.load_model(args.model)
    cfg = ad.judge_cfg(model, model["info"].get("camera", "cam1"))
    backbone = ad.Backbone().to(device)
    out = Path(args.out) if args.out else ROOT / "runs" / (time.strftime("robust-%Y%m%d-%H%M%S-") + args.level)
    out.mkdir(parents=True, exist_ok=True)
    base_modes = tuple(sorted({ad.RATIO_MODES.get(m, m) for m in args.modes}))
    rng = np.random.default_rng(0)

    turns = []
    for pdir in sorted(Path(args.frames).expanduser().iterdir()):
        if not pdir.is_dir():
            continue
        for k, frames in enumerate(ad.read_dataset_dir(pdir)):
            if len(frames) < 12:
                continue
            T, ng = base_type(pdir.name)
            turns.append({"key": "%s#%d" % (pdir.name, k), "type": T, "ng": ng or turn_has_defect(frames),
                          "frames": frames})
    print("바퀴 %d개 (불량 %d), 장치 %s" % (len(turns), sum(t["ng"] for t in turns), device))

    # 비율 방식 기준값: 흔들기 없는 정상 바퀴에서 종류마다 최대 × MARGIN
    rows, base = [], {}
    P = perturbations(args.level)
    for kind, p in P:
        name = label(kind, p)
        per = {}
        for t in turns:
            fr = apply(t["frames"], kind, p, cfg, rng)
            res, nd = score(fr, cfg, backbone, device, model["banks"].get(t["type"]), base_modes)
            per[t["key"]] = (res, nd)
        if kind == "none":
            base = per
            thr = {}
            for t in turns:
                if t["ng"] or base[t["key"]][0] is None:
                    continue
                for m in args.modes:
                    v = float(np.max(base[t["key"]][0][m])) if m in base[t["key"]][0] else None
                    if v is not None:
                        thr.setdefault(t["type"], {})
                        thr[t["type"]][m] = max(thr[t["type"]].get(m, 0), v)
            ratio_thr = {T: {m: v * (MARGIN_R if m in ad.RATIO_MODES else MARGIN) for m, v in d.items()}
                         for T, d in thr.items()}
        row = {"name": name, "kind": kind, "p": p, "modes": {}, "health": {}}
        href = model.get("health_ref") or {}
        stat = {"ok": 0, "warn": 0, "bad": 0}
        vals = {}
        for t in turns:
            res, nd = per[t["key"]]
            if res is None:
                stat["bad"] += 1
                continue
            c = ad.health_check(res["_health"], href.get(t["type"]) or href.get("_all"))
            stat[c["status"]] += 1
            for q in ("bright_ratio", "sharp_ratio", "move_px", "band_px", "tilt_deg", "size_w_ratio"):
                if c.get(q) is not None:
                    vals.setdefault(q, []).append(c[q])
        row["health"] = {"status": stat, "median": {q: float(np.median(v)) for q, v in vals.items()}}
        for m in args.modes:
            fa_f = fa_t = n_f = 0
            worst_normal = 0.0
            ng_hit, ng_n, ng_ratio, dent_kept = 0, 0, [], []
            lost = 0
            for t in turns:
                res, nd = per[t["key"]]
                if res is None or m not in res:
                    lost += 1
                    continue
                th = (model["thresholds"].get(t["type"]) or {}).get(m)
                if th is None:
                    th = (ratio_thr.get(t["type"]) or {}).get(m)
                if th is None:
                    continue
                sc = res[m]
                if t["ng"]:
                    ng_n += 1
                    ng_hit += int(sc.max() > th)
                    ng_ratio.append(float(sc.max() / th))
                    b = base[t["key"]][0]
                    if b is not None and m in b:
                        bth = th
                        dent = set(np.nonzero(b[m] > bth)[0]) if m in b else set()
                        now = set(np.nonzero(sc > th)[0])
                        dent_kept.append((len(dent & now), len(dent)))
                else:
                    n_f += len(sc)
                    fa_f += int((sc > th).sum())
                    fa_t += int(sc.max() > th)
                    worst_normal = max(worst_normal, float(sc.max() / th))
            row["modes"][m] = {"fa_frames": fa_f, "n_frames": n_f, "fa_turns": fa_t, "worst_normal_ratio": worst_normal,
                               "ng_hit": ng_hit, "ng_n": ng_n, "ng_min_ratio": min(ng_ratio) if ng_ratio else None,
                               "dent_frames_kept": dent_kept, "lost_turns": lost}
        rows.append(row)
        s = row["modes"].get(args.modes[0])
        print("%-20s %s: 정상 헛경보 %d/%d장, 정상 최대 %.2f배, 불량 %d/%d (최소 %.2f배)" % (
            name, args.modes[0], s["fa_frames"], s["n_frames"], s["worst_normal_ratio"], s["ng_hit"], s["ng_n"],
            s["ng_min_ratio"] or 0), flush=True)

    # 실제 다른 조명·카메라 사진(정상)
    real = []
    for root in args.real:
        for pdir in sorted(Path(root).expanduser().iterdir()):
            if not pdir.is_dir():
                continue
            for k, frames in enumerate(ad.read_dataset_dir(pdir)):
                if len(frames) < 12:
                    continue
                T, _ = base_type(pdir.name)
                res, nd = score(frames, cfg, backbone, device, model["banks"].get(T), base_modes)
                e = {"key": "%s#%d (%s)" % (pdir.name, k, Path(root).name), "frames": len(frames), "dropped": nd}
                if res is not None:
                    for m in args.modes:
                        th = (model["thresholds"].get(T) or {}).get(m)
                        if th is None:
                            th = (ratio_thr.get(T) or {}).get(m)
                        if m in res and th:
                            sc = res[m]
                            e[m] = {"max": float(sc.max()), "median": float(np.median(sc)), "thr": th,
                                    "ratio": float(sc.max() / th), "over": int((sc > th).sum())}
                real.append(e)
                print("실제 %s: %s" % (e["key"], {m: round(e[m]["ratio"], 2) for m in args.modes if m in e}), flush=True)

    rep = {"model": args.model, "modes": args.modes, "margin": MARGIN, "ratio_thresholds": ratio_thr, "rows": rows,
           "real": real}
    (out / "robust.json").write_text(json.dumps(rep, ensure_ascii=False, indent=1, default=float), encoding="utf-8")
    md = to_md(rep)
    (out / "robust.md").write_text(md, encoding="utf-8")
    print(md)
    print("결과: %s" % out)
    return 0


def to_md(rep):
    modes = rep["modes"]
    L = ["# 원기둥 판정 흔들기 영향", "",
         "칸: 정상 헛경보 장(정상 바퀴 6개 144장) / 정상 최대 점수÷기준값 / NG-M1 바퀴 검출 수(최소 점수÷기준값) / "
         "찍힘 장 유지(흔들기 없을 때 넘은 장 가운데 아직 넘는 장)", "",
         "| 흔들기 | " + " | ".join(modes) + " | 화면 상태 ok/warn/bad (가운데값: 밝기 비, 선명도 비, 이동 px, 띠 px, 기울기 °) |",
         "| --- " * (len(modes) + 2) + "|"]
    for r in rep["rows"]:
        cells = []
        for m in modes:
            s = r["modes"].get(m)
            if not s:
                cells.append("-")
                continue
            kept = s["dent_frames_kept"]
            ks = ", ".join("%d/%d" % k for k in kept) if kept else "-"
            cells.append("헛 %d · %.2f배 · 불량 %d/%d (%s배) · 찍힘 %s%s" % (
                s["fa_frames"], s["worst_normal_ratio"], s["ng_hit"], s["ng_n"],
                "-" if s["ng_min_ratio"] is None else "%.2f" % s["ng_min_ratio"], ks,
                "" if not s["lost_turns"] else " · 못 찾은 바퀴 %d" % s["lost_turns"]))
        h = r.get("health") or {}
        st, md = h.get("status", {}), h.get("median", {})
        cells.append("%d/%d/%d (%s)" % (st.get("ok", 0), st.get("warn", 0), st.get("bad", 0), ", ".join(
            "-" if md.get(q) is None else f % md[q] for q, f in (("bright_ratio", "%.2f"), ("sharp_ratio", "%.2f"),
                                                                ("move_px", "%.1f"), ("band_px", "%+.1f"),
                                                                ("tilt_deg", "%+.1f")))))
        L.append("| %s | %s |" % (r["name"], " | ".join(cells)))
    if rep["real"]:
        L += ["", "## 실제로 다른 조명·카메라에서 찍은 정상 바퀴(옛 사진)", "",
              "| 바퀴 | 장 | " + " | ".join(modes) + " |", "| --- " * (len(modes) + 2) + "|"]
        for e in rep["real"]:
            L.append("| %s | %d (뺀 %d) | %s |" % (e["key"], e["frames"], e["dropped"], " | ".join(
                "-" if m not in e else "%.2f배, 넘은 %d장" % (e[m]["ratio"], e[m]["over"]) for m in modes)))
    L += ["", "기준값은 모델 값(self ×%.2f, 비율 방식 ×%.2f)이다. 모델에 없으면 흔들기 없는 정상 바퀴로 잡은 값: %s" % (
        rep["margin"], MARGIN_R, json.dumps({T: {m: round(v, 3) for m, v in d.items()}
                                             for T, d in rep["ratio_thresholds"].items()}, ensure_ascii=False))]
    return "\n".join(L) + "\n"


if __name__ == "__main__":
    sys.exit(main())
