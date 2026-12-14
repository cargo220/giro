#!/usr/bin/env python3
# 롤러 위 원기둥 한 개(한 바퀴 사진 폴더)를 정상/불량으로 판정한다. 모델은 train/cylinder_train.py가 만든 models/cylinder_ad.pt.
#
#   python3 cylinder_judge.py dataset/inspect/20261214-190102          # inspect_record.py 폴더
#   python3 cylinder_judge.py dataset/inspect/20261214-190102 --type M1
#   python3 cylinder_judge.py dataset/frames/NG-M1                     # capture_dataset 부품 폴더(바퀴마다 한 줄)
#   python3 cylinder_judge.py <폴더> --heat worst.png                  # 가장 이상한 장의 열지도를 남긴다
#   python3 cylinder_judge.py <폴더> --show boxes.png                  # 원기둥을 찾은 상자만 그려 본다(모델 없이)
#
# 표준 출력에는 바퀴마다 JSON 한 줄만 낸다. 사람이 볼 설명은 표준 오류로 낸다.
#   {"result": "ok"|"ng"|"unknown", "score": 사진 점수 최댓값, "threshold": 기준값, "ratio": score/threshold,
#    "type": 종류, "mode": 방식, "worst": {"file", "angle_deg", "score"}, "over": [기준을 넘은 장], "frames": 쓴 장 수,
#    "dropped": 뺀 장 수, "elapsed_s": 걸린 초}
# unknown은 원기둥을 찾은 장이 MIN_FRAMES보다 적거나, 기준값이 없거나, 화면 상태(health)가 bad일 때다.
# "health": 학습 사진(기준 화면)과 견준 둘레 밝기·선명도 비, 원기둥 자리 이동, 반사 띠 이동·기울기, 상자 크기 비와
#   status(ok: 그대로 씀, warn: 판정은 내되 정상 원기둥 한 바퀴를 다시 찍어 기준을 다시 맞춤, bad: unknown).
#   한계는 cylinder_ad.HEALTH_LIMITS(2026-12-14 흔들기 시험에서 정함). 선명도 비가 0.5 밑(흐림)이면 --mode를 주지 않은 한
#   self 대신 selfr(바퀴 가운데값 비율, 흐림에 강함)로 판정하고 "mode_switched"에 적는다.
# 현장 PC(CPU)에서 돈다. ultralytics(yolov8n.pt 풀기)와 torch가 있어야 한다.

import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import torch

import cylinder_ad as ad

MIN_FRAMES = 8


def log(*a):
    print(*a, file=sys.stderr, flush=True)


def cylinder_color(frames):
    """원기둥 색 덩어리의 RGB 가운데값(종류 고르기용)."""
    vals = []
    for fr in frames:
        x, y, w, h, _ = fr["box"]
        sub = fr["rgb"][y:y + h, x:x + w]
        hsv = cv2.cvtColor(sub, cv2.COLOR_RGB2HSV)
        m = hsv[..., 1] >= 90
        if m.any():
            vals.append(np.median(sub[m], 0))
    return np.median(np.array(vals), 0) if vals else None


def pick_type(model, frames, want=None):
    if want:
        return want, False
    colors = model.get("colors") or {}
    c = cylinder_color(frames)
    if c is None or not colors:
        return None, True
    best = min(colors, key=lambda T: float(np.linalg.norm(np.asarray(colors[T]) - c)))
    return best, True


def show_boxes(frames, cfg, path):
    tiles = []
    for fr in frames[:12]:
        bgr = cv2.cvtColor(fr["rgb"], cv2.COLOR_RGB2BGR).copy()
        x0, y0, x1, y1 = cfg["search"]
        cv2.rectangle(bgr, (x0, y0), (x1 - 1, y1 - 1), (0, 255, 255), 1)
        box = ad.find_cylinder(fr["rgb"], cfg)
        if box:
            x, y, w, h, a = box
            cv2.rectangle(bgr, (x, y), (x + w - 1, y + h - 1), (0, 0, 255), 1)
            cv2.putText(bgr, str(a), (x, max(y - 3, 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 0, 255), 1)
        tiles.append(bgr)
    while len(tiles) % 4:
        tiles.append(np.zeros_like(tiles[0]))
    rows = [np.hstack(tiles[i:i + 4]) for i in range(0, len(tiles), 4)]
    cv2.imwrite(str(path), np.vstack(rows))
    log("찾는 영역(노랑)과 찾은 원기둥(빨강, 숫자는 넓이)을 %s에 그렸다" % path)


def judge_turn(name, frames, model, backbone, args):
    t0 = time.time()
    cfg = ad.judge_cfg(model, args.camera, args.config)          # 찾기 값은 지금 설정을 따른다
    over_cfg = ad.load_config(args.camera, args.config)
    if (over_cfg.get("crop"), over_cfg.get("scale")) != (model["cfg"]["crop"], model["cfg"]["scale"]):
        log("주의: config의 crop·scale이 모델과 달라 모델 값을 쓴다(바꾸려면 다시 학습)")
    keep, crops, shapes, dropped = ad.prepare(frames, cfg)
    res = {"name": name, "result": "unknown", "score": None, "threshold": None, "ratio": None, "type": None,
           "mode": None, "worst": None, "over": [], "frames": len(keep), "dropped": len(dropped)}
    if len(keep) < MIN_FRAMES:
        res["why"] = "원기둥을 찾은 장이 %d장뿐(%d장 넘게 있어야 한다)" % (len(keep), MIN_FRAMES)
        res["elapsed_s"] = round(time.time() - t0, 2)
        return res, None
    T, auto = pick_type(model, keep, args.type)
    mode = args.mode or model.get("default_mode", "selfz")
    bank = model["banks"].get(T)
    if bank is None and not mode.startswith("self") and mode != "gap":
        log("종류 %s의 정상 모음이 없어 selfz로 판정한다" % T)
        mode = "selfz"
    th = (model["thresholds"].get(T) or {}).get(mode)
    if th is None:
        th = (model["thresholds"].get("_any") or {}).get(mode)
    if args.threshold is not None:
        th = args.threshold
    href = model.get("health_ref") or {}
    health = ad.health_check(ad.turn_health(keep, crops, shapes, cfg), href.get(T) or href.get("_all"))
    sw = ad.BLUR_SWITCH.get(mode)
    if not args.mode and sw and health.get("sharp_ratio") is not None and health["sharp_ratio"] < sw[1]:
        res["mode_switched"] = "%s → %s (선명도 비 %.2f < %.2f)" % (mode, sw[0], health["sharp_ratio"], sw[1])
        mode = sw[0]
        th = (model["thresholds"].get(T) or {}).get(mode) or (model["thresholds"].get("_any") or {}).get(mode)
        if args.threshold is not None:
            th = args.threshold
    angles = [fr["angle"] for fr in keep]
    if mode == "gap":
        sc, info = ad.streak_gap(crops, shapes, cfg)
        maps = {mode: torch.zeros((len(keep),) + shapes.shape[1:])}
    else:
        base = ad.RATIO_MODES.get(mode, mode)
        feat = ad.features(backbone, crops)
        maps, inner = ad.score_maps(feat, angles, shapes, cfg, bank, modes=(base,))
        sc, where = ad.frame_scores(maps[base], inner)
        if base != mode:
            res["raw_score"] = round(float(np.max(sc)), 3)
            sc = ad.turn_ratio(sc)
            maps = {mode: maps[base]}
    i = int(np.argmax(sc))
    res.update({"type": T, "type_auto": auto, "mode": mode, "score": round(float(sc[i]), 3),
                "threshold": None if th is None else round(float(th), 3),
                "worst": {"file": keep[i]["name"], "angle_deg": round(angles[i], 1), "score": round(float(sc[i]), 3)}})
    if th is not None:
        res["ratio"] = round(float(sc[i] / th), 3)
        res["over"] = [keep[k]["name"] for k in range(len(keep)) if sc[k] > th]
        res["result"] = "ng" if sc[i] > th else "ok"
    else:
        res["why"] = "기준값이 없다(종류 %s, 방식 %s)" % (T, mode)
    res["health"] = health
    if health["status"] == "bad" and not args.ignore_health:
        # 조명·카메라가 판정이 무너지는 범위까지 바뀌었다. 점수는 남기되 판정은 믿지 않는다
        res["result_raw"] = res["result"]
        res["result"] = "unknown"
        res["why"] = "화면 상태 bad: " + "; ".join(health["why"])
    if dropped:
        res["dropped_why"] = ["%s %s" % d for d in dropped[:5]]
    res["elapsed_s"] = round(time.time() - t0, 2)
    heat = (crops[i], maps[mode][i], shapes[i], cfg["inset"])
    return res, heat


def main(argv=None):
    ap = argparse.ArgumentParser(description="롤러 위 원기둥 한 바퀴 사진 폴더를 정상/불량으로 판정")
    ap.add_argument("folder", help="inspect_record.py 폴더(frame-*.png, meta.jsonl) 또는 capture_dataset 부품 폴더")
    ap.add_argument("--type", help="종류(M1, M2, M3). 없으면 원기둥 색으로 고른다")
    ap.add_argument("--mode", choices=ad.MODES + tuple(ad.RATIO_MODES) + ("gap",),
                    help="방식(기본: 모델에 적힌 값). selfr는 self 점수를 바퀴 가운데값으로 나눈 비율, gap은 띠 끊김 규칙(원래 화면 px)")
    ap.add_argument("--model", default=str(ad.MODEL_PATH))
    ap.add_argument("--camera", default="cam1")
    ap.add_argument("--config", default=str(ad.CONFIG_PATH))
    ap.add_argument("--threshold", type=float, help="기준값을 손으로 준다")
    ap.add_argument("--heat", help="가장 이상한 장의 열지도 PNG(바퀴가 여럿이면 이름 뒤에 번호)")
    ap.add_argument("--show", help="모델 없이 원기둥 찾은 상자만 그려 이 PNG에 남긴다")
    ap.add_argument("--threads", type=int, default=4, help="CPU 스레드 수(현장 PC에서 셀과 나눠 쓴다)")
    ap.add_argument("--ignore-health", action="store_true", help="화면 상태가 bad여도 판정을 낸다(시험용)")
    args = ap.parse_args(argv)

    torch.set_num_threads(args.threads)
    torch.set_grad_enabled(False)
    turns = ad.read_any(args.folder)
    if args.show:
        show_boxes(turns[0][1], ad.load_config(args.camera, args.config), args.show)
        return 0
    if not Path(args.model).exists():
        raise SystemExit("모델이 없다: %s (3301에서 train/cylinder_train.py로 만든다)" % args.model)
    t0 = time.time()
    model = ad.load_model(args.model)
    backbone = ad.Backbone()
    log("모델 %s (%s), 읽기 %.1f초" % (args.model, model["info"].get("made"), time.time() - t0))
    for k, (name, frames) in enumerate(turns):
        res, heat = judge_turn(name, frames, model, backbone, args)
        print(json.dumps(res, ensure_ascii=False), flush=True)
        log("%s: %s  점수 %s / 기준 %s  (%s, %s, %d장, %.1f초)" % (
            name, {"ok": "정상", "ng": "불량", "unknown": "모름"}[res["result"]], res["score"], res["threshold"],
            res["type"], res["mode"], res["frames"], res["elapsed_s"]))
        h = res.get("health")
        if h:
            log("  화면 상태 %s%s" % (h["status"], "" if not h["why"] else ": " + "; ".join(h["why"])))
        if args.heat and heat is not None:
            p = Path(args.heat)
            if len(turns) > 1:
                p = p.with_name("%s-%d%s" % (p.stem, k, p.suffix))
            ad.heat_png(p, *heat)
    return 0


if __name__ == "__main__":
    sys.exit(main())
