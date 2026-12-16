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
#    "dropped": 뺀 장 수, "streak": 이웃해 이어서 넘은 장 수, "max_gap_deg": 본 각도의 가장 큰 빈 곳, "elapsed_s": 걸린 초}
# 라인 검사 폴더는 찍힌 순서의 마지막 한 바퀴만 쓴다("trimmed": 앞에서 뺀 장 수, last_lap).
# ng는 찍힌 순서로 이웃한 NEED_ADJACENT장 넘게 이어서 기준을 넘었을 때다. 이웃하지 않고 넘은 장이 FEW_OVER장 이하면
# 흩어진 헛경보로 보고 ok다(over_verdict).
# unknown은 원기둥을 찾은 장이 MIN_FRAMES보다 적거나, 여러 장이 넘었는데 붙어 있지 않거나, 불량을 못 찾았는데 본 각도에
#   MAX_GAP_DEG보다 큰 빈 곳이 있을 때다(못 본 곳을 정상이라 하지 않는다). 이때는 "relook": true(한 바퀴 더 보면 정한다).
#   기준값이 없거나 화면 상태(health)가 bad일 때도 unknown이지만 "relook": false다(다시 돌려도 같다).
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
# 이웃한 이만큼의 장(찍힌 순서로 붙어 있고 둘레 각도 차가 max_gap 이하)이 함께 기준을 넘어야 불량이다.
# 한 장만 넘으면 헛경보일 수도, 약한 찍힘일 수도 있어 정하지 않고 unknown(한 바퀴 더 보면 정한다)을 낸다
# (2026-12-15 Fable 검토와 검증). 찍힘은 둘레 약 25°라 7.5°마다 찍은 NG-M1은 5~7장이 이어서 넘었다.
# 2026-12-16 현장: 초록 정상(150814)과 노랑 NG-M1(154219)이 둘 다 1.17배·이웃 2장으로 같았다(3장으로 올렸더니 NG-M1을
# 놓쳤다). 장 수로는 못 가르니 2장을 두고, 정상품이 기준 가까이 오는 M2·M3는 기준값을 현장 정상품으로 올린다
# (config/cylinder.json threshold_scale, field_scale). 노랑 NG-M1은 M1 기준으로 본다.
NEED_ADJACENT = 2
FEW_OVER = 2        # 이웃하지 않고 이만큼 이하로 넘으면 흩어진 헛경보로 보고 정상(빨강 정상 151006: 한 장 1.34배)


def field_scale(args, part_type):
    """config/cylinder.json 카메라 칸의 threshold_scale(종류별 기준값 배율, 현장 정상품으로 맞춘 값). 없으면 1."""
    try:
        return float((ad.load_config(args.camera, args.config).get("threshold_scale") or {}).get(part_type, 1.0))
    except Exception:
        return 1.0


def over_verdict(n_over, streak, need=NEED_ADJACENT, few=FEW_OVER):
    """기준을 넘은 장 수와 이웃해 넘은 최대 장 수로 (결과, 한 바퀴 더 볼지). 빈 각도·화면 상태는 따로 본다."""
    if n_over <= 0:
        return "ok", False
    if streak >= need:
        return "ng", False
    if n_over <= few:
        return "ok", False
    return "unknown", True
# 원기둥을 찾은 장 사이가 이 각도보다 크게 비면 그 사이를 못 본 것이다. 불량을 못 찾았어도 정상이라 하지 않고
# unknown을 낸다(카메라가 1초 멈추면 약 38°가 사진 없이 지나간다). 라인 검사는 약 6.4°, 촬영 도구는 15°마다 찍는다.
MAX_GAP_DEG = 20.0
# 라인 검사 폴더(벨트 위치 d가 있는 장)는 찍힌 순서의 마지막 한 바퀴(REV_MM + 이만큼)만 판정한다. 같은 폴더에 한 바퀴 넘게
# 쌓인 사진(사진이 모자라 더 돎, 뒤로 돎)은 미끄럼으로 각도가 어긋나면 찍힘 사진이 다른 바퀴의 같은 찍힘과 견줘져 점수가
# 떨어졌다(검증 12-15: NG-M1 두 구간 101장은 1.05배·한 장만 넘음 → 정상, 마지막 한 바퀴 53장은 1.27~1.42배 → 불량).
LAST_LAP_MARGIN_MM = 10.0


def last_lap(frames, rev_mm=None, margin_mm=LAST_LAP_MARGIN_MM):
    """찍힌 순서의 끝에서부터 벨트 위치 범위가 rev_mm + margin_mm 안에 드는 장까지만 남긴다. (남긴 장, 뺀 장 수).
    벨트 위치(d)가 없는 장이 섞인 폴더(capture_dataset 바퀴)는 그대로 둔다."""
    rev_mm = ad.REV_MM if rev_mm is None else rev_mm
    if not frames or any(fr.get("d") is None for fr in frames):
        return frames, 0
    lo = hi = frames[-1]["d"]
    start = len(frames) - 1
    for k in range(len(frames) - 2, -1, -1):
        d = frames[k]["d"]
        if max(hi, d) - min(lo, d) > rev_mm + margin_mm:
            break
        lo, hi, start = min(lo, d), max(hi, d), k
    return frames[start:], start


def max_gap(angles):
    """각도(0~360)들을 둘레에 늘어놓았을 때 가장 크게 빈 각도. 두 장 아래면 360."""
    if len(angles) < 2:
        return 360.0
    a = sorted(float(x) % 360.0 for x in angles)
    return max([a[i + 1] - a[i] for i in range(len(a) - 1)] + [a[0] + 360.0 - a[-1]])


def over_streak(angles, over, gap_deg):
    """찍힌 순서로 이웃한(둘레 각도 차 gap_deg 이하) 장이 이어서 기준을 넘은 가장 긴 수.
    각도순으로 세면 두 바퀴의 사진이 번갈아 끼어 이어짐이 끊겼다. 마지막 장과 첫 장도 각도가 가까우면 잇는다(한 바퀴 경계)."""
    n = len(angles)

    def near(i, j):
        d = abs(float(angles[i]) - float(angles[j])) % 360.0
        return min(d, 360.0 - d) <= gap_deg
    runs = []
    i = 0
    while i < n:
        if not over[i]:
            i += 1
            continue
        j = i
        while j + 1 < n and over[j + 1] and near(j, j + 1):
            j += 1
        runs.append((i, j))
        i = j + 1
    best = max((b - a + 1 for a, b in runs), default=0)
    if len(runs) >= 2 and runs[0][0] == 0 and runs[-1][1] == n - 1 and near(n - 1, 0):
        best = max(best, (runs[0][1] + 1) + (n - runs[-1][0]))
    return best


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
    frames, trimmed = last_lap(frames, getattr(args, "rev_mm", None))
    keep, crops, shapes, dropped = ad.prepare(frames, cfg)
    # relook: unknown일 때 한 바퀴 더 보면 정할 수 있는가(빈 각도·장 수·한 장만 넘음). 화면 상태 bad·기준값 없음은 아니다
    res = {"name": name, "result": "unknown", "relook": False, "score": None, "threshold": None, "ratio": None,
           "type": None, "mode": None, "worst": None, "over": [], "frames": len(keep), "dropped": len(dropped),
           "trimmed": trimmed}
    if len(keep) < MIN_FRAMES:
        res["relook"] = True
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
    elif th is not None:
        th = th * field_scale(args, T)
    href = model.get("health_ref") or {}
    health = ad.health_check(ad.turn_health(keep, crops, shapes, cfg), href.get(T) or href.get("_all"))
    sw = ad.BLUR_SWITCH.get(mode)
    if not args.mode and sw and health.get("sharp_ratio") is not None and health["sharp_ratio"] < sw[1]:
        res["mode_switched"] = "%s → %s (선명도 비 %.2f < %.2f)" % (mode, sw[0], health["sharp_ratio"], sw[1])
        mode = sw[0]
        th = (model["thresholds"].get(T) or {}).get(mode) or (model["thresholds"].get("_any") or {}).get(mode)
        if args.threshold is not None:
            th = args.threshold
        elif th is not None:
            th = th * field_scale(args, T)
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
    gap = max_gap(angles)
    res["max_gap_deg"] = round(gap, 1)
    if th is not None:
        over = [bool(sc[k] > th) for k in range(len(keep))]
        res["ratio"] = round(float(sc[i] / th), 3)
        res["over"] = [keep[k]["name"] for k in range(len(keep)) if over[k]]
        res["streak"] = over_streak(angles, over, args.max_gap)
        n_over = sum(over)
        res["result"], relook = over_verdict(n_over, res["streak"], args.need_adjacent, getattr(args, "few_over", FEW_OVER))
        if res["result"] == "unknown":
            # 여러 장이 넘었는데 이어지지 않았다. 헛경보일 수도, 약한 찍힘일 수도 있어 한 바퀴 더 본다
            res["result_raw"] = "ok"
            res["relook"] = relook
            res["why"] = "기준을 넘은 장 %d장이 이어지지 않았다(이어서 %d장, %d장 넘어야 불량). 한 바퀴 더 보면 정한다" % (
                n_over, res["streak"], args.need_adjacent)
        elif res["result"] == "ok" and n_over:
            res["why"] = "기준을 넘은 장 %d장이 흩어져 있어 정상으로 본다(이어서 %d장, %d장 넘어야 불량)" % (
                n_over, res["streak"], args.need_adjacent)
        if res["result"] == "ok" and gap > args.max_gap:
            # 본 곳에서 불량을 못 찾았을 뿐, 못 본 각도가 있다. 찾은 불량(ng)은 그대로 둔다
            res["result_raw"] = "ok"
            res["result"] = "unknown"
            res["relook"] = True
            res["why"] = "원기둥을 본 각도에 %.0f° 빈 곳이 있다(%.0f° 넘으면 못 본 것)" % (gap, args.max_gap)
    else:
        res["why"] = "기준값이 없다(종류 %s, 방식 %s)" % (T, mode)
    res["health"] = health
    if health["status"] == "bad" and not args.ignore_health:
        # 조명·카메라가 판정이 무너지는 범위까지 바뀌었다. 점수는 남기되 판정은 믿지 않는다
        res.setdefault("result_raw", res["result"])
        res["result"] = "unknown"
        res["relook"] = False           # 다시 돌려도 같다. 모델을 다시 학습하거나 조명·카메라를 맞춘다
        res["why"] = "화면 상태 bad: " + "; ".join(health["why"])
    if dropped:
        res["dropped_why"] = ["%s %s" % d for d in dropped[:5]]
    res["elapsed_s"] = round(time.time() - t0, 2)
    heat = (crops[i], maps[mode][i], shapes[i], cfg["inset"])
    return res, heat


class Judge:
    """한 프로세스 안에서 거듭 판정한다(arm_cmd.py sort loop). 모델과 백본은 처음 한 번만 읽는다.
    judge_dir(폴더)는 main이 바퀴마다 내는 JSON과 같은 사전을 돌려주고, 폴더에 judge.json과 heat.png를 남긴다."""

    def __init__(self, model=None, camera="cam1", config=None, threads=4, max_gap=MAX_GAP_DEG, rev_mm=None):
        # rev_mm: 원기둥 한 바퀴의 벨트 거리. 라인 설정(config/line.yaml rev_mm)과 같아야 한다(sort loop가 넘긴다).
        # 표식 시험으로 rev_mm을 고쳤는데 판정이 113.1에 머물면, 실제 한 바퀴가 더 길 때 둘레 일부를 안 보고도 다 봤다고 했다
        self.args = argparse.Namespace(
            type=None, mode=None, model=str(model or ad.MODEL_PATH), camera=camera,
            config=str(config or ad.CONFIG_PATH), threshold=None, threads=threads, ignore_health=False,
            need_adjacent=NEED_ADJACENT, few_over=FEW_OVER, max_gap=float(max_gap),
            rev_mm=ad.REV_MM if rev_mm is None else float(rev_mm))
        self.model = None
        self.backbone = None

    def load(self):
        """모델을 읽고 (경로, 만든 때)를 돌려준다. 모델 파일이 없으면 FileNotFoundError."""
        if self.model is None:
            if not Path(self.args.model).exists():
                raise FileNotFoundError("모델이 없다: %s (3301에서 train/cylinder_train.py로 만든다)" % self.args.model)
            torch.set_num_threads(self.args.threads)
            torch.set_grad_enabled(False)
            self.model = ad.load_model(self.args.model)
            self.backbone = ad.Backbone()
        return self.args.model, self.model["info"].get("made")

    def judge_dir(self, folder, type_=None):
        self.load()
        name, frames = ad.read_any(folder, self.args.rev_mm)[0]
        args = argparse.Namespace(**vars(self.args))
        args.type = type_
        res, heat = judge_turn(name, frames, self.model, self.backbone, args)
        folder = Path(folder)
        (folder / "judge.json").write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
        if heat is not None:
            ad.heat_png(folder / "heat.png", *heat)
        return res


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
    ap.add_argument("--need-adjacent", type=int, default=NEED_ADJACENT,
                    help="이웃한 몇 장이 함께 기준을 넘어야 불량인가(1이면 한 장만 넘어도 불량)")
    ap.add_argument("--few-over", type=int, default=FEW_OVER,
                    help="이웃하지 않고 이만큼 이하로 넘으면 흩어진 헛경보로 보고 정상")
    ap.add_argument("--rev-mm", type=float, default=ad.REV_MM,
                    help="원기둥 한 바퀴의 벨트 거리(config/line.yaml rev_mm과 같게). inspect 폴더의 각도와 마지막 한 바퀴에 쓴다")
    ap.add_argument("--max-gap", type=float, default=MAX_GAP_DEG,
                    help="원기둥을 본 각도가 이보다 크게 비면 정상 대신 unknown(이웃 장의 각도 차 한계도 이 값)")
    args = ap.parse_args(argv)

    torch.set_num_threads(args.threads)
    torch.set_grad_enabled(False)
    turns = ad.read_any(args.folder, args.rev_mm)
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
