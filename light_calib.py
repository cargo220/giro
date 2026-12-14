#!/usr/bin/env python3
# cam1이 밀렸는지, 위 조명(링)이 바뀌었는지 짧게 확인하고, 카메라가 밀린 만큼 셀 좌표를 옮긴다.
# 설계: docs/superpowers/specs/2026-12-14-light-calib-design.md, 현장 순서: docs/2026-12-14-light-calib.md
#
#   python3 light_calib.py ref --camera dataset/frames/M1            # 카메라 기준(지금 셀 좌표와 짝인 화면)
#   python3 light_calib.py ref --light dataset/frames/M1 --type M1   # 조명 기준(종류마다, 한 바퀴 폴더)
#   python3 light_calib.py check dataset/inspect/20261215-101500     # 한 바퀴 폴더: 카메라 + 조명
#   python3 light_calib.py check --snap                              # 셀을 닫은 채 카메라 포트로 몇 장(카메라·초점만)
#   python3 light_calib.py check --topic                             # 셀이 떠 있을 때 /camera/image_raw 몇 장(카메라·초점만)
#   python3 light_calib.py check 지금.png --ref 옛.png                # 저장한 기준 대신 아무 화면과 견준다
#   python3 light_calib.py fix                                       # 마지막 check의 카메라 이동만큼 옮긴 값을 보인다
#   python3 light_calib.py fix --only roi,center --apply             # 고른 값만, y를 받은 뒤 쓴다
#
# 카메라: 기준 화면에서 움직이지 않는 자리(롤러 틀 모서리, 위 나사, 왼쪽 볼트, 오른쪽 아래 물체)의 21×21 조각을 고르고,
#   지금 화면에서 조각마다 ±14 px 안을 찾는다(국소 밝기로 나눈 그림끼리 정규 상관이라 조명 밝기에 덜 흔들린다).
#   맞은 조각으로 이동·회전·크기를 푼다(RANSAC 뒤 최소 제곱). 셀 좌표마다 이 변환을 적용해 옮긴다.
#   원기둥·색 부품, 벨트 안쪽, 왼쪽 탁자(부품이 놓였다 치워진다), 찾는 영역 테두리(셀 화면에 그려진다)는 조각에서 뺀다.
#   한계는 셀 정렬·집기 기준이다(정렬 허용 오차 1 px ≈ 0.8 mm): 벨트 가운데 이동 ≤1.5 px·회전 ≤0.5° 괜찮음,
#   ≤6 px·≤1.5° 주의(fix로 값을 옮긴다), 그 밖이나 맞은 조각 6개 미만은 다시 맞춰야 함.
# 조명: 판정(cylinder_judge.py)과 같은 규칙이다. 한 바퀴 폴더면 cylinder_ad.health_for로 판정과 같은 길로 화면 상태를 재고
#   모델의 학습 사진(health_ref)과 HEALTH_LIMITS로 견준다. ok 괜찮음, warn 주의(정상 원기둥 한 바퀴를 찍어
#   train/run_3301.sh로 판정 기준을 다시 맞춘다), bad 다시 맞춰야 함(조명을 되돌리거나 초점을 맞춘다).
#   판정이 괜찮음이어도 조명이 기준 사진 때와 달라졌으면 알린다(결과는 바꾸지 않는다): 판정 상태의 띠 기울기 2° 넘게,
#   띠 이동 1.5 px 넘게, 밝기 비 0.9~1.1 밖, 또는 띠 모양 닮음 0.9 밑. 띠 모양 닮음은 한 바퀴 가운데값의 세 채널 최솟값
#   그림을 조명 기준과 카메라 이동을 되돌려 견준 값이다. 12-14 자료에서 같은 조명 두 바퀴끼리 0.93~0.997, 옛 조명↔새 조명은
#   0.72~0.91이었고(띠 기울기 차이 3~5°, M2 밝기 −15%), 판정은 옛 조명 사진에서도 헛경보가 없었다(3301 흔들기 시험).
# 기준은 config/light_ref.json과 config/light_ref/에, 마지막 결과는 state/light_check.json(현장 기록용, 판정은 읽지 않는다)에,
# 비교 그림은 captures/light-check-<시각>.png에 남긴다. 설정 파일은 fix --apply에서 y를 받은 뒤에만 쓰고,
# 쓰기 전 사본을 state/light_calib_backup/<시각>/에 둔다.

import argparse
import copy
import datetime as dt
import json
import math
import re
import shutil
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent
REF_PATH = ROOT / "config" / "light_ref.json"
STATE_PATH = ROOT / "state" / "light_check.json"
BACKUP_DIR = ROOT / "state" / "light_calib_backup"
CAPTURES = ROOT / "captures"

CAMERA = "cam1"
LINE = "line1"
ROI_SCRIPTS = ("camera-obj.py", "camera-color.py")
DEFAULT_ROI = (95, 152, 182, 83)        # 2026-12-10에 정한 찾는 영역(camera-obj.py·camera-color.py)
BELT_CENTER = (199.0, 193.0)            # 카메라 이동을 재는 자리(line.yaml center, 벨트 가운데)
W, H = 320, 240

HALF = 10                # 조각 반폭(21×21)
SEARCH = 14              # 조각을 찾는 범위 ±px
N_LANDMARKS = 14
SPACING = 22             # 조각 가운데끼리 최소 거리
MIN_SCORE = 0.6          # 이보다 덜 닮으면 그 조각은 못 찾은 것
RANSAC_PX = 1.5
SAT_EXCLUDE = 90         # 이보다 채도가 높으면 원기둥·색 부품으로 보고 뺀다
TABLE_X = 60             # 이보다 왼쪽(탁자)은 뺀다
BELT_MARGIN = (8, 12)    # 찾는 영역(벨트)을 좌우 8 px, 위 12 px 넓혀 화면 아래 끝까지 조각에서 뺀다. 벨트와 그 위 부품이 움직인다
STD_MAX = 6.0            # 기준 사진이 여러 장일 때 장마다 이보다 흔들리는 자리는 뺀다
SPREAD_WARN = 1.0        # 조각 하나를 빼고 풀 때 벨트 가운데 값이 이보다 흔들리면 주의(조각이 한쪽에 몰림)

CAM_LIMITS = {"move_px": (1.5, 6.0), "rot_deg": (0.5, 1.5), "scale": (0.01, 0.02), "min_matched": 6}
# 초점 비(지금/기준) 주의·다시 맞춤 경계. 표지 조각 모서리로 재서 판정의 둘레 값보다 예민하다:
# 12-14 스냅을 흐리면 σ0.7 0.38, σ1 0.23, σ1.5 0.14, σ2 0.10, σ3 0.055. 초점이 맞은 화면끼리는
# (기준 한 장 대비 JPEG 스냅·셀 화면·옛 cam1 사진) 0.4~0.8이었다. 판정은 σ1 근처에서 selfr로 바꾸고
# σ3 넘게 흐리면 못 믿으니 그 두 곳에 맞췄다. 한 바퀴 폴더에서는 판정 쪽 선명도 비도 같이 본다.
SHARP_LIMITS = (0.3, 0.06)
SIM_NOTICE = 0.9                # 띠 모양 닮음이 이보다 낮으면 알린다(같은 조명 0.93~0.997, 옛↔새 조명 0.72~0.91)
NOTICE = {"tilt_deg": 2.0, "band_px": 1.5, "bright": (0.9, 1.1)}   # 판정 상태가 이 밖이면 "조명이 달라졌다"고 알린다
MIN_TURN_FRAMES = 8             # 조명 판정에 드는 한 바퀴 장 수(판정 MIN_FRAMES와 같다)

WORDS = {"ok": "괜찮음", "warn": "주의", "redo": "다시 맞춰야 함", "unknown": "모름"}
RANK = {"ok": 0, "warn": 1, "redo": 2}


def now_iso():
    return dt.datetime.now().astimezone().isoformat(timespec="seconds")


def rel(p):
    p = Path(p)
    try:
        return str(p.resolve().relative_to(ROOT))
    except ValueError:
        return str(p)


# ---------------------------------------------------------------- 화면 읽기

class Scene:
    """비교할 화면 하나. rgb는 원래 화면(320×240) RGB, 여러 장이면 가운데값이다.
    std는 장마다 흔들린 정도(회색, 여러 장일 때만), single은 초점을 잴 한 장이다."""

    def __init__(self, rgb, std=None, frames=1, source="", time=None, single=None):
        self.rgb = rgb
        self.std = std
        self.frames = frames
        self.source = source
        self.time = time
        self.single = rgb if single is None else single


def roi_outline_mask(rois, shape=(H, W), width=1):
    m = np.zeros(shape, np.uint8)
    for x, y, w, h in rois:
        cv2.rectangle(m, (int(x), int(y)), (int(x + w - 1), int(y + h - 1)), 1, 2 * width + 1)
    return m


def clean_overlays(rgb, rois=(DEFAULT_ROI,), extra=None):
    """화면에 그려진 찾는 영역 테두리(셀 화면·스냅)와 extra 마스크를 둘레 색으로 메운다."""
    m = roi_outline_mask(rois)
    if extra is not None:
        m = np.maximum(m, extra.astype(np.uint8))
    if not m.any():
        return rgb
    return cv2.inpaint(rgb, m * 255, 3, cv2.INPAINT_TELEA)


def grid_mask(qvga_bgr, step=20):
    """camera_snap.py --grid가 그린 격자(회색 170·90 선, 노랑 숫자)를 찾아 마스크로. 없으면 None."""
    img = qvga_bgr.astype(np.int16)
    gray_line = (img[..., 0] == img[..., 1]) & (img[..., 1] == img[..., 2]) & np.isin(img[..., 0], (90, 170))
    cols = [x for x in range(step, W, step) if gray_line[:, x].mean() > 0.6]
    if len(cols) < 5:
        return None
    m = np.zeros(qvga_bgr.shape[:2], np.uint8)
    m[:, ::step] = 1
    m[::step, :] = 1
    yellow = (img[..., 0] == 0) & (img[..., 1] == 255) & (img[..., 2] == 255)
    m |= cv2.dilate(yellow.astype(np.uint8), np.ones((3, 3), np.uint8))
    return m


def to_qvga(bgr):
    """읽은 그림(BGR)을 원래 화면 크기로. 640×480 스냅(2배로 키운 것)은 반으로 줄이고 격자를 지운다.
    (RGB, 격자 마스크 또는 None)"""
    if bgr.shape[:2] == (2 * H, 2 * W):
        q = bgr[::2, ::2].copy()
        return cv2.cvtColor(q, cv2.COLOR_BGR2RGB), grid_mask(q)
    if bgr.shape[:2] != (H, W):
        bgr = cv2.resize(bgr, (W, H), interpolation=cv2.INTER_AREA)
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), None


def read_rgb(path, rois=(DEFAULT_ROI,)):
    bgr = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if bgr is None:
        raise SystemExit("사진을 읽지 못했다: %s" % path)
    rgb, grid = to_qvga(bgr)
    return clean_overlays(rgb, rois, grid)


def file_time(path):
    """사진·폴더가 찍힌 때(ISO 글). 스냅 이름, capture_dataset JSON, inspect_record meta.jsonl, 파일 시각 순으로 본다."""
    path = Path(path)
    m = re.search(r"(\d{8})-(\d{6})", path.name)
    if m:
        d, t = m.groups()
        return "%s-%s-%sT%s:%s:%s" % (d[:4], d[4:6], d[6:], t[:2], t[2:4], t[4:])
    if path.is_dir():
        meta = path / "meta.jsonl"
        if meta.exists():
            for line in meta.read_text(encoding="utf-8").splitlines():
                try:
                    t = json.loads(line).get("time")
                except ValueError:
                    continue
                if t:
                    return dt.datetime.fromtimestamp(float(t)).astimezone().isoformat(timespec="seconds")
        for j in sorted(path.glob("*.json")):
            try:
                t = json.loads(j.read_text(encoding="utf-8")).get("time")
            except ValueError:
                continue
            if t:
                return t
    try:
        return dt.datetime.fromtimestamp(path.stat().st_mtime).astimezone().isoformat(timespec="seconds")
    except OSError:
        return None


def scene_from_frames(frames, source="", when=None):
    """여러 장(RGB) → 가운데값 화면. 돌아가는 원기둥·움직이는 벨트는 흐려지고 서 있는 자리가 남는다."""
    st = np.stack(frames)
    rgb = np.median(st, axis=0).astype(np.uint8)
    std = None
    if len(frames) > 2:
        gray = np.stack([cv2.cvtColor(f, cv2.COLOR_RGB2GRAY) for f in frames]).astype(np.float32)
        std = gray.std(axis=0)
    return Scene(rgb, std, len(frames), source, when, frames[len(frames) // 2])


def load_scene(path, rois=(DEFAULT_ROI,), limit=60):
    """사진 한 장 또는 폴더(그 안의 PNG 전부, 많으면 고르게 limit장) → Scene."""
    path = Path(path)
    if path.is_dir():
        files = sorted(path.glob("*.png"))
        if not files:
            raise SystemExit("폴더에 PNG가 없다: %s" % path)
        if len(files) > limit:
            files = [files[int(i)] for i in np.linspace(0, len(files) - 1, limit)]
        return scene_from_frames([read_rgb(f, rois) for f in files], rel(path), file_time(path))
    if not path.exists():
        raise SystemExit("사진이 없다: %s" % path)
    return Scene(read_rgb(path, rois), source=rel(path), time=file_time(path))


# ---------------------------------------------------------------- 카메라 이동

def gray_f(rgb):
    return cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY).astype(np.float32)


def local_norm(rgb):
    """국소 밝기·대비로 나눈 그림. 조명 세기가 바뀌어도 모서리 모양은 같게 남는다."""
    g = cv2.GaussianBlur(gray_f(rgb), (0, 0), 1.0)
    mu = cv2.GaussianBlur(g, (0, 0), 6)
    sd = np.sqrt(cv2.GaussianBlur((g - mu) ** 2, (0, 0), 6)) + 4.0
    return ((g - mu) / sd).astype(np.float32)


def exclusion_mask(scene, rois=(DEFAULT_ROI,)):
    """조각을 고르지 않을 자리(1)."""
    hsv = cv2.cvtColor(scene.rgb, cv2.COLOR_RGB2HSV)
    ex = ((hsv[..., 1] > SAT_EXCLUDE) & (hsv[..., 2] > 40)).astype(np.uint8)
    ex = cv2.dilate(ex, np.ones((15, 15), np.uint8))
    ex[:, :TABLE_X] = 1
    mx, my = BELT_MARGIN
    for x, y, w, h in rois:                                         # 2026-12-10 영역이면 (87, 140)~(285, 240)
        ex[max(int(y) - my, 0):, max(int(x) - mx, 0):int(x + w) + mx] = 1
    ex |= cv2.dilate(roi_outline_mask(rois), np.ones((5, 5), np.uint8))
    if scene.std is not None:
        ex |= (scene.std > STD_MAX).astype(np.uint8)
    return ex


def pick_landmarks(scene, n=N_LANDMARKS, rois=(DEFAULT_ROI,)):
    """기준 화면에서 움직이지 않는 자리의 조각 가운데 [(x, y)]. 모서리 점수(최소 고윳값)가 큰 순서로, SPACING만큼 떨어뜨린다."""
    score = cv2.cornerMinEigenVal(gray_f(scene.rgb), 7)
    score[exclusion_mask(scene, rois) > 0] = 0
    b = HALF + SEARCH + 2
    score[:b, :] = 0
    score[-b:, :] = 0
    score[:, :b] = 0
    score[:, -b:] = 0
    floor = 0.002 * float(score.max()) if score.max() > 0 else 1.0     # 원기둥이 있는 화면에서도 12개 넘게 고르게 낮게 둔다
    pts = []
    s = score.copy()
    for _ in range(n):
        y, x = np.unravel_index(int(np.argmax(s)), s.shape)
        if s[y, x] <= floor:
            break
        pts.append((int(x), int(y)))
        s[max(0, y - SPACING):y + SPACING, max(0, x - SPACING):x + SPACING] = 0
    return pts


def _subpixel(r, px, py):
    dx = dy = 0.0
    if 0 < px < r.shape[1] - 1:
        l, c, rr = r[py, px - 1], r[py, px], r[py, px + 1]
        den = l - 2 * c + rr
        if den < 0:
            dx = float(np.clip(0.5 * (l - rr) / den, -0.5, 0.5))
    if 0 < py < r.shape[0] - 1:
        u, c, d = r[py - 1, px], r[py, px], r[py + 1, px]
        den = u - 2 * c + d
        if den < 0:
            dy = float(np.clip(0.5 * (u - d) / den, -0.5, 0.5))
    return dx, dy


def match_landmarks(ref_rgb, cur_rgb, pts):
    """조각마다 지금 화면에서 찾은 이동 [(x, y, dx, dy, 닮음)]. 찾는 범위 끝에 걸리면 닮음을 0으로 둔다."""
    a, b = local_norm(ref_rgb), local_norm(cur_rgb)
    out = []
    for x, y in pts:
        t = a[y - HALF:y + HALF + 1, x - HALF:x + HALF + 1]
        y0, x0 = y - HALF - SEARCH, x - HALF - SEARCH
        win = b[y0:y + HALF + SEARCH + 1, x0:x + HALF + SEARCH + 1]
        if t.shape != (2 * HALF + 1, 2 * HALF + 1) or win.shape != (2 * (HALF + SEARCH) + 1,) * 2:
            continue
        r = cv2.matchTemplate(win, t, cv2.TM_CCOEFF_NORMED)
        _, best, _, (px, py) = cv2.minMaxLoc(r)
        if px in (0, r.shape[1] - 1) or py in (0, r.shape[0] - 1):
            best = 0.0                                              # 범위 끝: 더 멀리 갔을 수 있다
        sx, sy = _subpixel(r, px, py)
        out.append((x, y, px + sx - SEARCH, py + sy - SEARCH, float(best)))
    return out


def fit_similarity(P, Q):
    """P → Q 닮음 변환(이동·회전·크기) 최소 제곱. 2×3."""
    n = len(P)
    M = np.zeros((2 * n, 4))
    v = np.zeros(2 * n)
    M[0::2] = np.column_stack([P[:, 0], -P[:, 1], np.ones(n), np.zeros(n)])
    M[1::2] = np.column_stack([P[:, 1], P[:, 0], np.zeros(n), np.ones(n)])
    v[0::2], v[1::2] = Q[:, 0], Q[:, 1]
    (a, b, tx, ty), *_ = np.linalg.lstsq(M, v, rcond=None)
    return np.array([[a, -b, tx], [b, a, ty]])


def fit_motion(matches):
    """맞은 조각들 → {"A" 2×3(기준 화면 좌표 → 지금 화면 좌표), "rot_deg", "scale", "matched", "pairs", "rms"}. 못 풀면 None."""
    good = [m for m in matches if m[4] >= MIN_SCORE]
    if len(good) < 3:
        return None
    P = np.float32([[m[0], m[1]] for m in good])
    Q = P + np.float32([[m[2], m[3]] for m in good])
    A0, inl = cv2.estimateAffinePartial2D(P, Q, method=cv2.RANSAC, ransacReprojThreshold=RANSAC_PX,
                                          maxIters=2000, confidence=0.999)
    if A0 is None:
        return None
    keep = inl.ravel().astype(bool)
    A = A0
    for _ in range(2):                                              # 맞은 것으로 다시 풀고, 다시 고른다
        if keep.sum() < 3:
            return None
        A = fit_similarity(P[keep].astype(float), Q[keep].astype(float))
        err = np.hypot(*(P @ A[:, :2].T + A[:, 2] - Q).T)
        keep = err < RANSAC_PX
    if keep.sum() < 3:
        return None
    err = np.hypot(*(P[keep] @ A[:, :2].T + A[:, 2] - Q[keep]).T)
    return {"A": A, "rot_deg": math.degrees(math.atan2(A[1, 0], A[0, 0])), "scale": math.hypot(A[0, 0], A[1, 0]),
            "matched": int(keep.sum()), "found": len(good), "rms": float(np.sqrt(np.mean(err ** 2))),
            "pairs": [(float(P[i, 0]), float(P[i, 1]), float(Q[i, 0]), float(Q[i, 1])) for i in np.nonzero(keep)[0]]}


def apply_motion(A, p):
    A = np.asarray(A, float)
    return (float(A[0, 0] * p[0] + A[0, 1] * p[1] + A[0, 2]), float(A[1, 0] * p[0] + A[1, 1] * p[1] + A[1, 2]))


def _sharp(g):
    lap = cv2.Laplacian(g, cv2.CV_32F)
    return float(lap.var()) / (float(g.mean()) + 10.0) ** 2


def sharpness_ratio(ref_rgb, cur_rgb, motion):
    """맞은 조각 자리의 밝기로 나눈 라플라시안 분산 비(지금 / 기준)의 가운데값. 초점이 흐려지면 내려간다."""
    if not motion:
        return None
    a, b = gray_f(ref_rgb), gray_f(cur_rgb)
    vals = []
    for x, y, x2, y2 in motion["pairs"]:
        x, y, x2, y2 = (int(round(v)) for v in (x, y, x2, y2))
        pa = a[y - HALF:y + HALF + 1, x - HALF:x + HALF + 1]
        pb = b[y2 - HALF:y2 + HALF + 1, x2 - HALF:x2 + HALF + 1]
        if pa.shape == pb.shape == (2 * HALF + 1, 2 * HALF + 1):
            s = _sharp(pa)
            if s > 0:
                vals.append(_sharp(pb) / s)
    return float(np.median(vals)) if vals else None


def _level(value, lim):
    return "ok" if value <= lim[0] else ("warn" if value <= lim[1] else "redo")


def center_spread(motion, at):
    """조각을 하나씩 빼고 다시 풀었을 때 at의 예측이 흔들리는 폭(px, 가장 큰 값). 조각이 한쪽에 몰리면 커진다."""
    pairs = motion["pairs"]
    if len(pairs) < 5:
        return None
    P = np.array([[p[0], p[1]] for p in pairs], float)
    Q = np.array([[p[2], p[3]] for p in pairs], float)
    full = np.array(apply_motion(motion["A"], at))
    worst = 0.0
    for i in range(len(pairs)):
        keep = np.arange(len(pairs)) != i
        worst = max(worst, float(np.hypot(*(np.array(apply_motion(fit_similarity(P[keep], Q[keep]), at)) - full))))
    return worst


def camera_verdict(motion, n_landmarks, at=BELT_CENTER, sharp=None):
    """카메라 이동 판정 {"status", "dx_px", "dy_px", "rot_deg", "scale", "matched", "landmarks", "sharp_ratio",
    "spread_px", "at", "why"}."""
    out = {"status": "ok", "dx_px": None, "dy_px": None, "rot_deg": None, "scale": None,
           "matched": motion["matched"] if motion else 0, "landmarks": int(n_landmarks),
           "sharp_ratio": None if sharp is None else round(sharp, 3), "spread_px": None,
           "at": [float(at[0]), float(at[1])], "why": []}
    if not motion or motion["matched"] < CAM_LIMITS["min_matched"]:
        out["status"] = "redo"
        out["why"].append("맞은 표지 %d/%d개(%d개 넘게 있어야 한다): 카메라가 크게 움직였거나 가려졌다" % (
            out["matched"], n_landmarks, CAM_LIMITS["min_matched"]))
        return out
    nx, ny = apply_motion(motion["A"], at)
    dx, dy = nx - at[0], ny - at[1]
    spread = center_spread(motion, at)
    out.update(dx_px=round(dx, 2), dy_px=round(dy, 2), rot_deg=round(motion["rot_deg"], 2),
               scale=round(motion["scale"], 4), spread_px=None if spread is None else round(spread, 2),
               A=[[round(float(v), 6) for v in row] for row in motion["A"]])
    checks = [
        (_level(math.hypot(dx, dy), CAM_LIMITS["move_px"]), "이동 %.1f px" % math.hypot(dx, dy)),
        (_level(abs(motion["rot_deg"]), CAM_LIMITS["rot_deg"]), "회전 %.2f°" % motion["rot_deg"]),
        (_level(abs(motion["scale"] - 1.0), CAM_LIMITS["scale"]), "크기 %.3f배(카메라 높이가 바뀜)" % motion["scale"]),
    ]
    if spread is not None and spread > SPREAD_WARN:
        checks.append(("warn", "표지가 한쪽에 몰려 (%g, %g)의 값이 ±%.1f px 흔들린다(가린 것을 치우고 다시 본다)" % (
            at[0], at[1], spread)))
    if sharp is not None:
        lo_warn, lo_redo = SHARP_LIMITS
        checks.append(("ok" if sharp >= lo_warn else ("warn" if sharp >= lo_redo else "redo"), "초점 비 %.2f" % sharp))
    for level, text in checks:
        if level != "ok":
            out["why"].append(text)
        if RANK[level] > RANK[out["status"]]:
            out["status"] = level
    return out


# ---------------------------------------------------------------- 셀 좌표 읽기·옮기기·쓰기
#
# 값은 항목 하나씩 다룬다(flatten): "OBJ_ROI camera-obj.py", "view_enter", "center", "px_per_mm", "camera_ref arm2/pick_cyl" ….
# 항목마다 무리(group)가 있어 --only로 고른다: roi(OBJ_ROI·view), center(center·px_per_mm), ref(camera_ref).

GROUPS = ("roi", "center", "ref")


def _script_roi(path):
    m = re.search(r"^OBJ_ROI = \(([^)]*)\)", Path(path).read_text(encoding="utf-8"), re.M)
    if not m:
        raise SystemExit("%s에서 OBJ_ROI 줄을 찾지 못했다" % path)
    return [int(v) for v in m.group(1).split(",")]


def _yaml_num(text, key):
    found = re.findall(r"^\s+%s:\s*\"?(-?[\d.]+)" % re.escape(key), text, re.M)
    if len(found) != 1:
        raise SystemExit("line.yaml에 %s 줄이 %d개다(1개여야 한다)" % (key, len(found)))
    return float(found[0])


def read_values(root=ROOT):
    """cam1 화면 좌표에 묶인 셀 설정값. {"obj_roi": {스크립트: [x, y, w, h]}, "center": [x, y], "px_per_mm",
    "view_enter", "view_exit", "axis", "camera_refs": {"팔/자세": [u, v]}}"""
    root = Path(root)
    cam = json.loads((root / "config" / "camera.json").read_text(encoding="utf-8"))
    rois = {}
    for s in ROI_SCRIPTS:
        sc = cam.get("scripts", {}).get(s, {})
        v = sc.get(CAMERA, {}).get("OBJ_ROI", sc.get("defaults", {}).get("OBJ_ROI"))
        rois[s] = [int(x) for x in v] if v is not None else _script_roi(root / s)
    text = (root / "config" / "line.yaml").read_text(encoding="utf-8")
    axis = re.findall(r"^\s+axis:\s*\"?([xy])\"?", text, re.M)
    poses = json.loads((root / "config" / "arm_poses.json").read_text(encoding="utf-8"))
    refs = {}
    for arm, recs in poses.items():
        for name, rec in (recs or {}).items():
            r = rec.get("camera_ref") if isinstance(rec, dict) else None
            if r and r.get("line") == LINE:
                refs["%s/%s" % (arm, name)] = [int(r["u"]), int(r["v"])]
    return {"obj_roi": rois, "center": [_yaml_num(text, "center_x"), _yaml_num(text, "center_y")],
            "px_per_mm": _yaml_num(text, "px_per_mm"),
            "view_enter": _yaml_num(text, "view_enter"), "view_exit": _yaml_num(text, "view_exit"),
            "axis": axis[0] if axis else "y", "camera_refs": refs}


def flatten(values):
    """{항목 이름: (무리, 값)}. 값은 비교할 수 있게 목록·숫자로 둔다."""
    out = {}
    for s, roi in values["obj_roi"].items():
        out["OBJ_ROI %s" % s] = ("roi", [int(v) for v in roi])
    out["view_enter"] = ("roi", float(values["view_enter"]))
    out["view_exit"] = ("roi", float(values["view_exit"]))
    out["center"] = ("center", [float(v) for v in values["center"]])
    if values.get("px_per_mm") is not None:
        out["px_per_mm"] = ("center", float(values["px_per_mm"]))
    for k, uv in values["camera_refs"].items():
        out["camera_ref %s" % k] = ("ref", [int(v) for v in uv])
    return out


def unflatten(items, like):
    """flatten 꼴 {항목: 값}을 like(read_values 꼴) 위에 덮은 새 사전."""
    out = copy.deepcopy(like)
    for name, v in items.items():
        if name.startswith("OBJ_ROI "):
            out["obj_roi"][name[len("OBJ_ROI "):]] = list(v)
        elif name.startswith("camera_ref "):
            out["camera_refs"][name[len("camera_ref "):]] = list(v)
        elif name == "center":
            out["center"] = list(v)
        else:
            out[name] = v
    return out


def propose(A, base, only=GROUPS):
    """base(기준 화면 때 값)를 카메라 이동 A(기준 화면 좌표 → 지금 화면 좌표)로 옮긴 값. only에 없는 무리는 그대로 둔다.
    - ROI: 가운데를 A로 옮기고, 크기가 0.5 % 넘게 바뀌었으면 너비·높이도 그만큼 키우거나 줄인다. 화면 안으로 잘라 넣는다.
    - view_exit·view_enter: 기준 때 ROI 위·아래 끝(축이 x면 왼·오른 끝)과의 거리를 그대로 두고 새 ROI에 붙인다.
    - center: A로 옮긴다(0.1 px). px_per_mm: 크기가 0.5 % 넘게 바뀌었을 때만 그 비로 고친다.
    - camera_ref: A로 옮겨 정수로."""
    A = np.asarray(A, float)
    scale = math.hypot(A[0, 0], A[1, 0])
    rescale = abs(scale - 1.0) >= 0.005
    new = copy.deepcopy(base)
    if "roi" in only:
        for s, (x, y, w, h) in base["obj_roi"].items():
            cx, cy = apply_motion(A, (x + w / 2.0, y + h / 2.0))
            nw, nh = (min(int(round(w * scale)), W), min(int(round(h * scale)), H)) if rescale else (w, h)
            nx = int(min(max(round(cx - nw / 2.0), 0), W - nw))
            ny = int(min(max(round(cy - nh / 2.0), 0), H - nh))
            new["obj_roi"][s] = [nx, ny, nw, nh]
        x, y, w, h = base["obj_roi"][ROI_SCRIPTS[0]]
        nx, ny, nw, nh = new["obj_roi"][ROI_SCRIPTS[0]]
        if base.get("axis", "y") == "y":
            lo, hi, nlo, nhi, top = y, y + h - 1, ny, ny + nh - 1, H - 1
        else:
            lo, hi, nlo, nhi, top = x, x + w - 1, nx, nx + nw - 1, W - 1
        new["view_exit"] = float(min(max(nlo + (base["view_exit"] - lo), 0), top))
        new["view_enter"] = float(min(max(nhi + (base["view_enter"] - hi), 0), top))
    if "center" in only:
        n = apply_motion(A, base["center"])
        new["center"] = [round(n[0], 1), round(n[1], 1)]
        if rescale and base.get("px_per_mm") is not None:
            new["px_per_mm"] = round(base["px_per_mm"] * scale, 3)
    if "ref" in only:
        for k, (u, v) in base["camera_refs"].items():
            n = apply_motion(A, (u, v))
            new["camera_refs"][k] = [int(round(n[0])), int(round(n[1]))]
    return new


def _backup(path, backup_dir):
    backup_dir.mkdir(parents=True, exist_ok=True)
    shutil.copy2(path, backup_dir / path.name)


def write_values(new, root=ROOT, backup_dir=None, expect=None):
    """new와 다른 항목만 파일에 쓴다(다른 줄·칸은 건드리지 않는다). expect(read_values 꼴)를 주면, 지금 파일이 그와
    다를 때(물어보는 사이 누가 고쳤을 때) 아무것도 쓰지 않고 멈춘다. 쓰기 전 backup_dir에 사본. 바뀐 파일 목록."""
    root = Path(root)
    backup_dir = Path(backup_dir or BACKUP_DIR / time.strftime("%Y%m%d-%H%M%S"))
    cur = read_values(root)
    if expect is not None and flatten(cur) != flatten(expect):
        raise SystemExit("물어보는 사이 설정 파일이 바뀌었다. 아무것도 쓰지 않았다. 다시 fix한다")
    want, have = flatten(new), flatten(cur)
    diff = {k: v for k, (g, v) in want.items() if k in have and have[k][1] != v}
    changed = []
    shown = (lambda p: rel(p)) if root == ROOT else str

    rois = {k[len("OBJ_ROI "):]: v for k, v in diff.items() if k.startswith("OBJ_ROI ")}
    if rois:
        p = root / "config" / "camera.json"
        data = json.loads(p.read_text(encoding="utf-8"))
        for s, roi in rois.items():
            data.setdefault("scripts", {}).setdefault(s, {}).setdefault(CAMERA, {})["OBJ_ROI"] = [int(v) for v in roi]
        _backup(p, backup_dir)
        p.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        changed.append(shown(p))

    nums = {}
    if "center" in diff:
        if diff["center"][0] != have["center"][1][0]:
            nums["center_x"] = "%.1f" % diff["center"][0]
        if diff["center"][1] != have["center"][1][1]:
            nums["center_y"] = "%.1f" % diff["center"][1]
    for k in ("view_enter", "view_exit"):
        if k in diff:
            nums[k] = "%.1f" % diff[k]
    if "px_per_mm" in diff:
        nums["px_per_mm"] = "%.3f" % diff["px_per_mm"]
    if nums:
        p = root / "config" / "line.yaml"
        text = p.read_text(encoding="utf-8")
        for k, v in nums.items():
            pat = re.compile(r"^(\s+%s:\s*)(-?[\d.]+)" % re.escape(k), re.M)
            text, n = pat.subn(lambda m: m.group(1) + v, text, count=1)
            if n != 1:
                raise SystemExit("line.yaml에서 %s 줄을 찾지 못했다" % k)
        _backup(p, backup_dir)
        p.write_text(text, encoding="utf-8")
        changed.append(shown(p))

    refs = {k[len("camera_ref "):]: v for k, v in diff.items() if k.startswith("camera_ref ")}
    if refs:
        p = root / "config" / "arm_poses.json"
        data = json.loads(p.read_text(encoding="utf-8"))
        for k, (u, v) in refs.items():
            arm, name = k.split("/", 1)
            ref = data.get(arm, {}).get(name, {}).get("camera_ref")
            if not ref:
                raise SystemExit("arm_poses.json에 %s의 camera_ref가 없다(그사이 지웠다)" % k)
            ref["u"], ref["v"] = int(u), int(v)
        _backup(p, backup_dir)
        p.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        changed.append(shown(p))
    return changed


# ---------------------------------------------------------------- 조명

def light_health(folder, part_type="M1", model_path=None, camera=CAMERA):
    """판정(cylinder_judge.py)과 같은 길로 잰 한 바퀴 화면 상태. {"status": ok|warn|redo|unknown, "turns": [...], "why": [...]}
    camera는 config/cylinder.json에서 찾기 값을 고를 이름이다(옛 cam1 보드 사진은 "cam1_337A32693233")."""
    out = {"status": "unknown", "turns": [], "why": []}
    try:
        import cylinder_ad as ad
        if not hasattr(ad, "health_for"):
            out["why"].append("cylinder_ad.health_for가 없다(판정 세션 코드가 들어오지 않았다)")
            return out
        model = ad.load_model(model_path) if model_path else ad.load_model()
        turns = ad.read_any(str(folder))
    except (Exception, SystemExit) as e:
        out["why"].append("판정 화면 상태를 재지 못했다: %s" % e)
        return out
    statuses = []
    for name, frames in turns:
        try:
            chk, _ = (ad.health_for(frames, model, part_type) if camera == CAMERA
                      else ad.health_for(frames, model, part_type, camera=camera))
        except Exception as e:
            out["why"].append("%s: 재지 못했다(%s)" % (name, e))
            continue
        st = {"ok": "ok", "warn": "warn", "bad": "redo"}.get(chk.get("status"), "redo")
        if st == "ok" and chk.get("bright_ratio") is None:
            st = "unknown"                                          # 모델에 기준 화면 값(health_ref)이 없다
            out["why"].append("%s: 판정 모델에 기준 화면 값이 없어 견주지 못했다" % name)
        row = {"turn": name, "frames": len(frames), "status": st}
        row.update({k: v for k, v in chk.items() if k != "status"})
        out["turns"].append(row)
        statuses.append(st)
        out["why"] += ["%s: %s" % (name, w) for w in chk.get("why", [])]
    for st in ("redo", "warn", "unknown", "ok"):                    # 나쁜 쪽부터
        if st in statuses:
            out["status"] = st
            break
    return out


def _cylinder_tools(camera=CAMERA):
    import cylinder_ad as ad
    try:
        cfg = ad.judge_cfg(ad.load_model(), camera) if hasattr(ad, "judge_cfg") else ad.load_config(camera)
    except Exception:
        cfg = ad.load_config(camera)
    return ad, cfg


def belt_level(rgb, roi=DEFAULT_ROI, inset=6):
    x, y, w, h = roi
    sub = rgb[y + inset:y + h - inset, x + inset:x + w - inset]
    return float(np.median(cv2.cvtColor(sub, cv2.COLOR_RGB2GRAY)))


def band_ref(folder, turn=0, rois=(DEFAULT_ROI,), camera=CAMERA):
    """한 바퀴 폴더 → 반사 띠 비교 재료 {"low", "box", "scene", "belt", "source", "time", "turn"}.
    low는 세 채널 최솟값(하얀 반사만 밝다)의 바퀴 가운데값, box는 원기둥 위 띠를 둘러싼 상자(x0, y0, x1, y1)다."""
    ad, cfg = _cylinder_tools(camera)
    turns = ad.read_any(str(folder))
    if turn >= len(turns):
        raise SystemExit("%s에 바퀴가 %d개뿐이다" % (folder, len(turns)))
    name, frames = turns[turn]
    rgbs = [clean_overlays(fr["rgb"], rois) for fr in frames]
    low = np.median(np.stack([f.min(axis=2) for f in rgbs]), axis=0).astype(np.float32)
    blobs = [ad.find_cylinder(f, cfg, with_mask=True) for f in rgbs]
    blobs = [b[1] for b in blobs if b]
    if len(blobs) < MIN_TURN_FRAMES:
        raise SystemExit("%s: 원기둥을 찾은 장이 %d장뿐이다" % (name, len(blobs)))
    mask = (np.mean(blobs, axis=0) >= 0.5).astype(np.uint8)
    inner = cv2.erode(mask, np.ones((5, 5), np.uint8)) > 0
    body = float(np.median(low[inner]))
    top = float(np.percentile(low[inner], 99.5))
    ys, xs = np.nonzero(inner & (low >= body + 0.5 * (top - body)))
    if len(xs) < 30:
        raise SystemExit("%s: 원기둥 위 반사 띠를 찾지 못했다" % name)
    x0, x1 = np.percentile(xs, [5, 95])
    y0, y1 = np.percentile(ys, [5, 95])
    box = [max(int(x0) - 6, 0), max(int(y0) - 8, 0), min(int(x1) + 6, W), min(int(y1) + 8, H)]
    scene = scene_from_frames(rgbs, "%s %s" % (rel(folder), name), file_time(folder))
    return {"low": low, "box": box, "scene": scene, "belt": belt_level(scene.rgb, rois[0]),
            "source": rel(folder), "time": file_time(folder), "turn": name}


def _phase(a, b):
    a = a - a.mean()
    b = b - b.mean()
    win = cv2.createHanningWindow((a.shape[1], a.shape[0]), cv2.CV_32F)
    (dx, dy), _ = cv2.phaseCorrelate(a.astype(np.float32), b.astype(np.float32), win)
    return dx, dy


def band_compare(ref, cur):
    """두 바퀴의 반사 띠 견주기. 카메라 이동을 되돌린 뒤 띠 상자 안을 맞대 {"similarity", "band_dx_px", "band_dy_px", "aligned"}.
    similarity는 남은 이동을 뺀 뒤의 정규 상관(1이 같다)."""
    pts = ref.get("landmarks") or pick_landmarks(ref["scene"])
    motion = fit_motion(match_landmarks(ref["scene"].rgb, cur["scene"].rgb, pts))
    low = cur["low"]
    aligned = bool(motion and motion["matched"] >= CAM_LIMITS["min_matched"])
    if aligned:
        low = cv2.warpAffine(low, np.asarray(motion["A"], np.float32), (W, H),
                             flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_REPLICATE)
    x0, y0, x1, y1 = ref["box"]
    a = ref["low"][y0:y1, x0:x1].astype(np.float32)
    b = low[y0:y1, x0:x1].astype(np.float32)
    dx, dy = _phase(a, b)
    b2 = cv2.warpAffine(b, np.float32([[1, 0, -dx], [0, 1, -dy]]), (b.shape[1], b.shape[0]),
                        borderMode=cv2.BORDER_REPLICATE)
    m = 4
    sim = float(np.corrcoef(a[m:-m, m:-m].ravel(), b2[m:-m, m:-m].ravel())[0, 1])
    return {"similarity": round(sim, 3), "band_dx_px": round(float(dx), 2), "band_dy_px": round(float(dy), 2),
            "aligned": aligned}


# ---------------------------------------------------------------- 기준 파일

def load_ref(path=REF_PATH):
    p = Path(path)
    return json.loads(p.read_text(encoding="utf-8")) if p.exists() else {}


def save_ref(ref, path=REF_PATH):
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    ref["note"] = ("light_calib.py 기준. camera: 카메라 기준 화면·표지 조각 자리·그 화면과 짝인 셀 설정값, "
                   "light.<종류>: 반사 띠 기준(한 바퀴 가운데값). 그림은 light_ref/에 있다. 손으로 고치지 않고 "
                   "light_calib.py ref로 다시 잡는다.")
    p.write_text(json.dumps(ref, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _save_png(rgb_or_gray, path):
    path.parent.mkdir(parents=True, exist_ok=True)
    img = rgb_or_gray if rgb_or_gray.ndim == 2 else cv2.cvtColor(rgb_or_gray, cv2.COLOR_RGB2BGR)
    cv2.imwrite(str(path), np.clip(img, 0, 255).astype(np.uint8))


def set_camera_ref(scene, values, ref_path=REF_PATH):
    """scene을 카메라 기준으로 저장한다. values는 이 화면과 짝인 셀 설정값."""
    ref_path = Path(ref_path)
    ref = load_ref(ref_path)
    rois = [tuple(r) for r in values["obj_roi"].values()]
    pts = pick_landmarks(scene, rois=rois)
    img = ref_path.parent / "light_ref" / "camera-scene.png"
    _save_png(scene.rgb, img)
    _save_png(scene.single, img.with_name("camera-single.png"))     # 초점 비는 한 장끼리 견준다
    ref["camera"] = {"source": scene.source, "time": scene.time, "frames": scene.frames, "made": now_iso(),
                     "scene": str(img.relative_to(ref_path.parent)), "landmarks": [list(p) for p in pts],
                     "values": values}
    save_ref(ref, ref_path)
    return ref["camera"]


def stored_camera(ref_path=REF_PATH):
    ref = load_ref(ref_path)
    cam = ref.get("camera")
    if not cam:
        return None, None
    img = Path(ref_path).parent / cam["scene"]
    bgr = cv2.imread(str(img))
    if bgr is None:
        raise SystemExit("카메라 기준 그림이 없다: %s" % img)
    single = cv2.imread(str(img.with_name("camera-single.png")))
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    return Scene(rgb, source=cam["source"], time=cam["time"],
                 single=None if single is None else cv2.cvtColor(single, cv2.COLOR_BGR2RGB)), cam


def set_light_ref(part_type, br, ref_path=REF_PATH):
    ref_path = Path(ref_path)
    ref = load_ref(ref_path)
    d = ref_path.parent / "light_ref"
    _save_png(br["low"], d / ("band-%s.png" % part_type))
    _save_png(br["scene"].rgb, d / ("light-%s-scene.png" % part_type))
    pts = pick_landmarks(br["scene"])
    ref.setdefault("light", {})[part_type] = {
        "source": br["source"], "turn": br["turn"], "time": br["time"], "made": now_iso(), "box": br["box"],
        "belt": round(br["belt"], 1), "band": "light_ref/band-%s.png" % part_type,
        "scene": "light_ref/light-%s-scene.png" % part_type, "landmarks": [list(p) for p in pts]}
    save_ref(ref, ref_path)
    return ref["light"][part_type]


def stored_light(part_type, ref_path=REF_PATH):
    ent = load_ref(ref_path).get("light", {}).get(part_type)
    if not ent:
        return None
    base = Path(ref_path).parent
    low = cv2.imread(str(base / ent["band"]), cv2.IMREAD_GRAYSCALE)
    bgr = cv2.imread(str(base / ent["scene"]))
    if low is None or bgr is None:
        return None
    return dict(ent, low=low.astype(np.float32), scene=Scene(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)),
                landmarks=[tuple(p) for p in ent["landmarks"]])


# ---------------------------------------------------------------- 살아 있는 카메라에서 받기

SNAP_TAIL = '''
import ubinascii
for n in range(FRAMES):
    img = sensor.snapshot()
    img.compress(quality=95)
    data = ubinascii.b2a_base64(img.bytearray()).strip()
    for i in range(0, len(data), 1500):
        print("LCIMG %d %s" % (n, data[i:i + 1500].decode()))
    print("LCEND %d" % n)
print("LCDONE")
'''


def snap_script(n=10, camera=CAMERA):
    """보드에 올릴 글: camera-obj.py 설정 부분(while True 앞, config/camera.json의 그 카메라 값을 넣음) + n장 보내기."""
    import camera_params
    import camera_snap
    from board_script import strip_comments
    vals, _ = camera_snap.script_values(camera, "obj")
    src = camera_params.apply((ROOT / "camera-obj.py").read_text(encoding="utf-8"), vals)
    return strip_comments(src[:src.index("while True:")] + "FRAMES = %d\n" % n + SNAP_TAIL)


def grab_snap(n=10, camera=CAMERA, out=print):
    """셀·IDE를 닫은 채 카메라 포트로 그림 없는 화면 n장(RGB). 찍는 설정(노출 8333 µs·0 dB)은 camera-obj.py와 같다."""
    import base64
    from camera_link import REBOOT_WAIT, find_camera_port, open_camera
    script = snap_script(n, camera)

    class Log:
        info = staticmethod(out)
    try:
        cam, _ = open_camera(find_camera_port(camera), "auto", Log)
    except Exception as exc:
        raise SystemExit("카메라를 열지 못했다: %s (셀·라인·OpenMV IDE가 쓰고 있으면 닫는다)" % exc)
    chunks, frames = {}, []
    try:
        cam.stop()
        end = time.time() + REBOOT_WAIT
        while time.time() < end:
            cam.read_stdout()
            time.sleep(0.05)
        cam.exec(script)
        cam.streaming(False)
        buf, t0, done = "", time.time(), False
        while time.time() - t0 < 30 + 3 * n and not done:
            buf += cam.read_stdout() or ""
            *lines, buf = buf.split("\n")
            for line in lines:
                line = line.strip()
                if line.startswith("LCIMG "):
                    _, k, data = line.split(" ", 2)
                    chunks.setdefault(int(k), []).append(data)
                elif line.startswith("LCEND "):
                    try:                                            # 조각을 잃은 장은 건너뛴다
                        jpg = base64.b64decode("".join(chunks.pop(int(line.split()[1]), [])))
                        bgr = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR) if jpg else None
                    except (ValueError, cv2.error):
                        bgr = None
                    if bgr is not None:
                        frames.append(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
                    else:
                        out("카메라: %s번째 장을 읽지 못해 건너뛴다" % line.split()[1])
                elif line == "LCDONE":
                    done = True
                elif "Error" in line or "Traceback" in line:
                    out("카메라: %s" % line)
            time.sleep(0.03)
    finally:
        try:
            cam.stop()
        finally:
            cam.disconnect()
    if not frames:
        raise SystemExit("카메라에서 화면을 받지 못했다")
    return frames


def grab_topic(n=10, line=LINE, timeout=15.0):
    """셀이 떠 있을 때 /camera/image_raw(rgb8)에서 n장. 찾는 영역 테두리가 그려져 있어 읽을 때 메운다."""
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    import devices
    ns = (devices.line(line).get("namespace") or "").strip("/")
    topic = ("/%s/camera/image_raw" % ns) if ns else "/camera/image_raw"
    frames = []
    rclpy.init()
    node = Node("light_calib")

    def on_image(msg):
        if msg.encoding == "rgb8" and len(frames) < n:
            frames.append(np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.width, 3).copy())

    node.create_subscription(Image, topic, on_image, 5)
    end = time.time() + timeout
    try:
        while len(frames) < n and time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if not frames:
        raise SystemExit("%s에서 화면을 받지 못했다(셀이 떠 있는지, ROS_DOMAIN_ID가 맞는지 본다)" % topic)
    return [cv2.resize(f, (W, H), interpolation=cv2.INTER_AREA) if f.shape[:2] != (H, W) else f for f in frames]


# ---------------------------------------------------------------- 확인

def _rois_for_cleaning(root, extra_values=None):
    """화면에 그려져 있을 수 있는 찾는 영역들: 지금 설정 값과 기준과 짝인 값(셀 화면·스냅이 그린다)."""
    rois = []
    for vals in (read_values(root), extra_values):
        for r in (vals or {}).get("obj_roi", {}).values():
            if tuple(r) not in rois:
                rois.append(tuple(r))
    return rois or [tuple(DEFAULT_ROI)]


def draw_check(path, scene, motion, base_values, new_values):
    """비교 그림: 지금 화면(2배)에 맞은 표지(초록, 이동을 4배로 늘린 화살표), 지금 찾는 영역·정렬 자리(회색),
    옮긴 값(노랑)을 그린다."""
    img = cv2.resize(cv2.cvtColor(scene.rgb, cv2.COLOR_RGB2BGR), None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
    if motion:
        for x, y, x2, y2 in motion["pairs"]:
            a = (int(2 * x2), int(2 * y2))
            b = (int(2 * (x2 + 4 * (x2 - x))), int(2 * (y2 + 4 * (y2 - y))))
            cv2.circle(img, a, 4, (0, 255, 0), 1)
            cv2.arrowedLine(img, (int(2 * x), int(2 * y)), b, (0, 255, 0), 1, tipLength=0.3)
    for vals, color in ((base_values, (160, 160, 160)), (new_values, (0, 255, 255))):
        if not vals:
            continue
        x, y, w, h = vals["obj_roi"][ROI_SCRIPTS[0]]
        cv2.rectangle(img, (2 * x, 2 * y), (2 * (x + w) - 1, 2 * (y + h) - 1), color, 1)
        cx, cy = vals["center"]
        cv2.drawMarker(img, (int(2 * cx), int(2 * cy)), color, cv2.MARKER_CROSS, 14, 1)
        for u, v in vals["camera_refs"].values():
            cv2.drawMarker(img, (2 * u, 2 * v), color, cv2.MARKER_TILTED_CROSS, 10, 1)
    cv2.putText(img, "green: landmarks (arrow x4)  gray: now  yellow: proposed", (6, 2 * H - 8),
                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
    path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(path), img)


def ref_digest(path):
    """--ref로 준 화면의 지문(같은 화면으로 두 번 옮기지 않게). 폴더면 PNG 이름·크기로 잰다."""
    import hashlib
    p = Path(path)
    h = hashlib.sha1()
    if p.is_dir():
        for f in sorted(p.glob("*.png")):
            h.update(("%s %d\n" % (f.name, f.stat().st_size)).encode())
    else:
        h.update(p.read_bytes())
    return h.hexdigest()[:16]


def run_check(src=None, ref_override=None, part_type="M1", snap=False, topic=False, n_frames=10,
              state_path=STATE_PATH, picture_dir=CAPTURES, out=print, root=ROOT, ref_path=REF_PATH, model_path=None,
              cyl_camera=CAMERA):
    """지금 화면을 기준과 견준다. 결과 사전을 돌려주고 state_path에 남긴다."""
    root = Path(root)
    stored_scene, stored_cam = (None, None) if ref_override else stored_camera(ref_path)
    rois = _rois_for_cleaning(root, stored_cam["values"] if stored_cam else None)

    if snap:
        frames = [clean_overlays(f, rois) for f in grab_snap(n_frames, out=out)]
        scene = scene_from_frames(frames, "카메라 포트 %d장" % len(frames), now_iso())
    elif topic:
        frames = [clean_overlays(f, rois) for f in grab_topic(n_frames)]
        scene = scene_from_frames(frames, "camera/image_raw %d장" % len(frames), now_iso())
    else:
        scene = load_scene(src, rois)

    # 카메라
    if ref_override:
        ref_scene = load_scene(ref_override, rois)
        pts = pick_landmarks(ref_scene, rois=rois)
        base_values, mode = read_values(root), "given"
        ref_info = {"ref": ref_scene.source, "ref_time": ref_scene.time, "ref_sha": ref_digest(ref_override)}
    elif stored_cam:
        ref_scene = stored_scene
        pts = [tuple(p) for p in stored_cam["landmarks"]]
        base_values, mode = stored_cam["values"], "stored"
        ref_info = {"ref": stored_cam["source"], "ref_time": stored_cam["time"], "ref_made": stored_cam.get("made")}
    else:
        ref_scene = None
    if ref_scene is None:
        camera = {"status": "unknown", "why": ["카메라 기준이 없다: python3 light_calib.py ref --camera <화면>"]}
        motion, base_values, mode = None, read_values(root), None
    else:
        motion = fit_motion(match_landmarks(ref_scene.rgb, scene.rgb, pts))
        sharp = sharpness_ratio(ref_scene.single, scene.single, motion)
        camera = camera_verdict(motion, len(pts), tuple(base_values["center"]), sharp)
        camera.update(ref_info)

    # 조명
    light = {"status": "unknown", "type": part_type, "why": []}
    lref = stored_light(part_type, ref_path)
    is_turn = src is not None and Path(src).is_dir() and scene.frames >= MIN_TURN_FRAMES
    if is_turn:
        lh = light_health(src, part_type, model_path, cyl_camera)
        light.update(status=lh["status"], turns=lh["turns"])
        light["why"] += lh["why"]
        if lref:
            try:
                cur = band_ref(src, 0, rois, cyl_camera)
                light.update(band_compare(lref, cur))
                light.update(ref=lref["source"], ref_time=lref["time"])
            except SystemExit as e:
                light["why"].append("띠를 견주지 못했다: %s" % e)
        else:
            light["why"].append("조명 기준(%s)이 없어 띠 모양은 견주지 않았다: python3 light_calib.py ref --light <폴더> --type %s"
                                % (part_type, part_type))
    else:
        light["why"].append("한 바퀴 사진(%d장 넘게)이 아니라 조명 판정은 하지 않았다(카메라·초점만 봄)" % (MIN_TURN_FRAMES - 1))
    if lref and lref.get("belt"):
        light["belt_bright_pct"] = round(100.0 * (belt_level(scene.rgb, rois[0]) / lref["belt"] - 1.0), 1)

    light["notices"] = light_notices(light)
    levels = [s for s in (camera["status"], light["status"]) if s in RANK]
    verdict = max(levels, key=RANK.get) if levels else "unknown"
    stamp = time.strftime("%Y%m%d-%H%M%S")
    result = {"time": now_iso(), "source": scene.source, "source_time": scene.time, "verdict": verdict,
              "camera": camera, "light": light, "base_values": base_values, "ref_mode": mode}
    new_values = propose(camera["A"], base_values) if camera.get("A") else None

    state_path = Path(state_path)
    state_path.parent.mkdir(parents=True, exist_ok=True)
    scene_png = state_path.with_name(state_path.stem + "-scene.png")
    _save_png(scene.rgb, scene_png)
    _save_png(scene.single, scene_png.with_name(state_path.stem + "-single.png"))
    result["scene"] = str(scene_png)
    if picture_dir:
        pic = Path(picture_dir) / ("light-check-%s.png" % stamp)
        draw_check(pic, scene, motion, read_values(root), new_values)
        result["picture"] = rel(pic)
    state_path.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    for line in report_lines(result):
        out(line)
    return result


def light_notices(light):
    """판정은 견디지만 조명이 기준 사진 때와 달라졌다는 알림 목록."""
    out = []
    for t in light.get("turns", []):
        bits = []
        if t.get("tilt_deg") is not None and abs(t["tilt_deg"]) > NOTICE["tilt_deg"]:
            bits.append("띠 기울기 %+.1f°" % t["tilt_deg"])
        if t.get("band_px") is not None and abs(t["band_px"]) > NOTICE["band_px"]:
            bits.append("띠 이동 %+.1f px" % t["band_px"])
        lo, hi = NOTICE["bright"]
        if t.get("bright_ratio") is not None and not lo <= t["bright_ratio"] <= hi:
            bits.append("밝기 %+.0f%%" % (100 * (t["bright_ratio"] - 1)))
        if bits:
            out.append("%s: %s (판정 학습 사진 대비)" % (t["turn"], ", ".join(bits)))
    if light.get("similarity") is not None and light["similarity"] < SIM_NOTICE:
        out.append("띠 모양 닮음 %.2f (같은 조명이면 0.93 넘음)" % light["similarity"])
    return out


def report_lines(r):
    cam, light = r["camera"], r["light"]
    lines = ["확인한 화면: %s%s" % (r["source"], " (%s)" % r["source_time"] if r.get("source_time") else "")]
    head = "카메라: %s" % WORDS[cam["status"]]
    if cam.get("dx_px") is not None:
        head += " — (%g, %g)에서 dx %+.1f dy %+.1f px, 회전 %+.2f°, 크기 %.3f, 표지 %d/%d개 맞음" % (
            cam["at"][0], cam["at"][1], cam["dx_px"], cam["dy_px"], cam["rot_deg"], cam["scale"],
            cam["matched"], cam["landmarks"])
        if cam.get("sharp_ratio") is not None:
            head += ", 초점 비 %.2f" % cam["sharp_ratio"]
    lines.append(head)
    if cam.get("ref"):
        lines.append("  기준 화면: %s (%s)" % (cam["ref"], cam.get("ref_time")))
    for w in cam.get("why", []):
        lines.append("  - %s" % w)
    if cam["status"] == "warn" and cam.get("dx_px") is not None:
        lines.append("  → 셀 좌표를 옮긴 값 보기: python3 light_calib.py fix%s" % (
            " --only <그 화면 때 정한 값: roi,center,ref 가운데>" if r.get("ref_mode") == "given" else ""))
    elif cam["status"] == "redo":
        lines.append("  → 카메라를 되돌리거나 다시 단 뒤 기준을 다시 잡는다(크게 밀렸으면 fix 값으로 정렬·집기를 먼저 확인)")

    lines.append("조명(%s): %s" % (light.get("type"), WORDS[light["status"]]))
    for t in light.get("turns", []):
        lines.append("  %s %d장: 판정 화면 상태 %s (밝기 비 %s, 선명도 비 %s, 띠 이동 %s px, 기울기 %s°, 자리 이동 %s px)" % (
            t["turn"], t["frames"], WORDS[t["status"]], t.get("bright_ratio"), t.get("sharp_ratio"),
            t.get("band_px"), t.get("tilt_deg"), t.get("move_px")))
    if light.get("similarity") is not None:
        lines.append("  띠 모양 닮음 %.2f (조명 기준 %s, %s), 띠 가로 이동 %+.1f px" % (
            light["similarity"], light.get("ref"), light.get("ref_time"), light["band_dy_px"]))
    if light.get("belt_bright_pct") is not None:
        lines.append("  벨트 밝기 %+.0f%% (조명 기준 대비)" % light["belt_bright_pct"])
    for w in light.get("why", []):
        lines.append("  - %s" % w)
    for n in light.get("notices", []):
        lines.append("  알림: %s" % n)
    if light.get("notices") and light["status"] == "ok":
        lines.append("  → 조명이 기준 사진 때와 달라졌다. 판정은 견디는 범위다. 시간이 있으면 조명을 되돌리거나 "
                     "정상 원기둥을 다시 찍어 train/run_3301.sh로 맞춘다")
    if light["status"] == "warn":
        lines.append("  → 정상 원기둥 한 바퀴를 찍어 train/run_3301.sh로 판정 기준을 다시 맞춘다")
    elif light["status"] == "redo":
        lines.append("  → 조명을 되돌리거나 초점을 맞춘 뒤 다시 확인한다. 그대로 쓰려면 정상품을 다시 찍어 학습한다")
    lines.append("종합: %s" % WORDS[r["verdict"]])
    if r.get("picture"):
        lines.append("비교 그림: %s" % r["picture"])
    return lines


# ---------------------------------------------------------------- 옮기기

def _load_json(path, default):
    p = Path(path)
    return json.loads(p.read_text(encoding="utf-8")) if p.exists() else default


def run_fix(state, root=ROOT, only=None, apply=False, confirm=None, out=print, backup_root=BACKUP_DIR,
            ref_path=REF_PATH, state_path=None, ledger_path=None):
    """마지막 check의 카메라 이동만큼 옮긴 셀 설정값을 보이고, apply면 confirm(물음)이 참일 때만 쓴다.
    항목마다 견준다: 지금 파일 값이 기준 때 값과 같을 때만 옮긴다. 이미 옮긴 값이거나 그사이 누가 고친 값은 건너뛴다
    (두 번 옮기거나 새로 가르친 값을 덮지 않게). 고른 무리(only) 밖의 줄·칸은 건드리지 않는다."""
    cam = state.get("camera") or {}
    if not cam.get("A"):
        out("카메라 이동을 재지 못해 옮길 값이 없다(check 결과: %s)" % WORDS.get(cam.get("status"), "없음"))
        return 2
    mode = state.get("ref_mode")
    ledger_path = Path(ledger_path or Path(state_path or STATE_PATH).with_name("light_calib_applied.json"))
    if mode == "given" and not only:
        out("--ref로 견준 결과는 옮길 값을 --only로 고른다(예: --only roi,center). 그 화면 때 정한 값만 고른다. "
            "지금 카메라로 다시 적은 camera_ref를 고르면 두 번 옮긴다")
        return 2
    only = tuple(only or GROUPS)
    if mode == "stored" and (load_ref(ref_path).get("camera") or {}).get("made") != cam.get("ref_made"):
        out("check 뒤에 카메라 기준을 다시 잡았다. 다시 check한 뒤 옮긴다")
        return 2
    if mode == "given":
        for e in _load_json(ledger_path, []):
            same = set(e.get("only", [])) & set(only)
            if e.get("ref_sha") == cam.get("ref_sha") and same:
                out("이 --ref 화면(%s)으로 %s를 이미 %s에 옮겼다. 다시 옮기지 않는다" % (
                    e.get("ref"), ",".join(sorted(same)), e.get("time")))
                return 2

    base = state["base_values"]
    cur = read_values(root)
    A = np.asarray(cam["A"], float)
    at = base["center"]
    moved = apply_motion(A, at)
    out("카메라 이동(%g, %g에서): dx %+.1f dy %+.1f px, 회전 %+.2f°, 크기 %.3f (판정 %s, 기준 %s)" % (
        at[0], at[1], moved[0] - at[0], moved[1] - at[1], math.degrees(math.atan2(A[1, 0], A[0, 0])),
        math.hypot(A[0, 0], A[1, 0]), WORDS.get(cam.get("status"), "-"), cam.get("ref")))
    bf, cf, nf = flatten(base), flatten(cur), flatten(propose(A, base, only))
    plan, rows = {}, []
    for name, (grp, bval) in bf.items():
        if grp not in only:
            continue
        nval = nf[name][1]
        cval = cf[name][1] if name in cf else None
        if cval is None:
            note = "건너뜀: 지금 파일에 없다"
        elif cval == nval:
            note = "이미 옮긴 값"
        elif cval != bval:
            note = "건너뜀: 기준 때와 다르다(그사이 고침, 손으로 본다)"
        elif nval == bval:
            note = "그대로"
        else:
            plan[name] = nval
            note = "옮김"
        rows.append((name, bval, cval, nval, note))
    out("%-32s %-22s %-22s %-22s %s" % ("값", "기준 때", "지금 파일", "옮긴 값", ""))
    for name, b, c, n, note in rows:
        out("%-32s %-22s %-22s %-22s %s" % (name, b, c, n, note))
    out("옮기지 않는 것: config/cylinder.json search(판정이 따라간다), 카메라→팔 보정(calib-arm2-cam1*.json, 블럭 집기), "
        "calib_arm.py가 보는 스크립트 파일 OBJ_ROI")
    if not plan:
        out("옮길 값이 없다")
        return 0
    if not apply:
        out("쓰려면: python3 light_calib.py fix%s --apply" % ("" if only == GROUPS else " --only " + ",".join(only)))
        return 0
    ask = confirm or (lambda q: input(q).strip().lower() in ("y", "yes", "ㅛ"))
    if cam.get("status") == "redo" and not ask("판정이 '다시 맞춰야 함'이다(%s). 그래도 쓸까? [y/N] " % "; ".join(
            cam.get("why", []))):
        out("쓰지 않았다")
        return 1
    if not ask("위 '옮김' %d개를 쓸까? 셀(cell.sh)·카메라 스크립트를 다시 띄워야 들어간다 [y/N] " % len(plan)):
        out("쓰지 않았다")
        return 1
    bdir = Path(backup_root) / time.strftime("%Y%m%d-%H%M%S")
    changed = write_values(unflatten(plan, cur), root, bdir, expect=cur)
    out("썼다: %s (사본: %s)" % (", ".join(changed), rel(bdir)))

    if mode == "stored":
        after = flatten(read_values(root))
        rest = [k for k, (g, v) in flatten(propose(A, base, GROUPS)).items() if after.get(k, (g, None))[1] != v]
        scene_png = Path(state["scene"]) if state.get("scene") else None
        if rest:
            out("아직 지금 카메라에 맞지 않는 값이 있어 카메라 기준은 그대로 둔다: %s. 다 옮기거나 손으로 맞춘 뒤 "
                "python3 light_calib.py ref --camera <지금 화면>으로 다시 잡는다" % ", ".join(rest))
        elif scene_png and scene_png.is_file():
            rgb = cv2.cvtColor(cv2.imread(str(scene_png)), cv2.COLOR_BGR2RGB)
            single = cv2.imread(str(scene_png.with_name(scene_png.name.replace("-scene.png", "-single.png"))))
            sc = Scene(rgb, source=state.get("source", ""), time=state.get("source_time"),
                       single=None if single is None else cv2.cvtColor(single, cv2.COLOR_BGR2RGB))
            set_camera_ref(sc, read_values(root), ref_path)
            out("값이 모두 지금 카메라에 맞아 카메라 기준을 지금 화면으로 옮겼다")
        else:
            out("check 화면 파일이 없어 카메라 기준은 그대로 둔다. python3 light_calib.py ref --camera <지금 화면>으로 다시 잡는다")
    else:
        led = _load_json(ledger_path, [])
        led.append({"time": now_iso(), "ref": cam.get("ref"), "ref_sha": cam.get("ref_sha"), "only": list(only),
                    "files": changed, "items": sorted(plan)})
        ledger_path.parent.mkdir(parents=True, exist_ok=True)
        ledger_path.write_text(json.dumps(led, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        out("--ref로 옮겼으니 저장한 카메라 기준은 건드리지 않았다. 지금 화면과 값이 맞으면 "
            "python3 light_calib.py ref --camera <지금 화면>으로 다시 잡는다")
    if state_path:
        state["fixed"] = {"time": now_iso(), "files": changed, "items": sorted(plan)}
        Path(state_path).write_text(json.dumps(state, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    out("cell.sh를 다시 띄우고, 부품 하나로 정렬 자리와 집기를 확인한다")
    return 0


# ---------------------------------------------------------------- 명령

CYL_CAMERA_HELP = "원기둥 찾기 값 이름(config/cylinder.json). 옛 cam1 보드 사진은 cam1_337A32693233"


def main(argv=None):
    ap = argparse.ArgumentParser(description="cam1 이동·위 조명 변화 확인과 셀 좌표 옮기기")
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("ref", help="기준을 잡는다")
    g = r.add_mutually_exclusive_group(required=True)
    g.add_argument("--camera", help="카메라 기준 화면(사진 또는 폴더). 지금 셀 설정값과 짝으로 저장한다")
    g.add_argument("--light", help="조명 기준 한 바퀴 폴더(inspect_record 또는 capture_dataset 부품 폴더)")
    r.add_argument("--type", default="M1", help="조명 기준의 원기둥 종류(기본 M1)")
    r.add_argument("--turn", type=int, default=0, help="폴더에 바퀴가 여럿이면 몇 번째(0부터)")
    r.add_argument("--cyl-camera", default=CAMERA, help=CYL_CAMERA_HELP)
    c = sub.add_parser("check", help="지금 화면을 기준과 견준다")
    c.add_argument("src", nargs="?", help="한 바퀴 폴더(조명까지) 또는 사진 한 장(카메라만)")
    c.add_argument("--snap", action="store_true", help="셀을 닫은 채 카메라 포트로 받는다")
    c.add_argument("--topic", action="store_true", help="셀이 떠 있을 때 /camera/image_raw에서 받는다")
    c.add_argument("--frames", type=int, default=10, help="--snap·--topic으로 받을 장 수")
    c.add_argument("--ref", help="저장한 카메라 기준 대신 이 화면과 견준다(한 번만 하는 옮기기)")
    c.add_argument("--type", default="M1", help="원기둥 종류(판정 상태와 띠 기준)")
    c.add_argument("--cyl-camera", default=CAMERA, help=CYL_CAMERA_HELP)
    f = sub.add_parser("fix", help="마지막 check의 카메라 이동만큼 셀 좌표를 옮긴다")
    f.add_argument("--only", help="옮길 값 무리: roi(OBJ_ROI·view), center(center·px_per_mm), ref(camera_ref). "
                                  "저장 기준이면 기본은 셋 다, --ref로 견준 결과면 꼭 고른다")
    f.add_argument("--apply", action="store_true", help="y를 받은 뒤 쓴다")
    args = ap.parse_args(argv)

    if args.cmd == "ref":
        if args.camera:
            vals = read_values()
            sc = load_scene(args.camera, _rois_for_cleaning(ROOT))
            cam = set_camera_ref(sc, vals)
            print("카메라 기준: %s (%s), 표지 %d개, 짝인 값 center %s, OBJ_ROI %s, camera_ref %s" % (
                cam["source"], cam["time"], len(cam["landmarks"]), vals["center"],
                vals["obj_roi"][ROI_SCRIPTS[0]], vals["camera_refs"]))
            if len(cam["landmarks"]) < 8:
                print("주의: 표지가 %d개뿐이다. 원기둥·부품을 치우고 다시 잡는 편이 낫다" % len(cam["landmarks"]))
        else:
            br = band_ref(args.light, args.turn, _rois_for_cleaning(ROOT), args.cyl_camera)
            ent = set_light_ref(args.type, br)
            print("조명 기준(%s): %s %s (%s), 띠 상자 %s, 벨트 밝기 %.0f" % (
                args.type, ent["source"], ent["turn"], ent["time"], ent["box"], ent["belt"]))
            print("조명을 옮겨 기준을 새로 잡았으면 원기둥 판정도 정상 한 바퀴씩 찍어 train/run_3301.sh로 다시 맞춘다")
        return 0
    if args.cmd == "check":
        if not (args.src or args.snap or args.topic):
            ap.error("check에는 폴더·사진, --snap, --topic 가운데 하나가 있어야 한다")
        res = run_check(args.src, args.ref, args.type, args.snap, args.topic, args.frames, cyl_camera=args.cyl_camera)
        return {"ok": 0, "warn": 1, "redo": 2}.get(res["verdict"], 3)
    if args.cmd == "fix":
        if not STATE_PATH.exists():
            print("check 결과가 없다: 먼저 python3 light_calib.py check …")
            return 2
        only = tuple(x.strip() for x in args.only.split(",") if x.strip()) if args.only else None
        bad = [x for x in (only or ()) if x not in GROUPS]
        if bad:
            ap.error("--only는 roi, center, ref 가운데서 고른다: %s" % bad)
        state = json.loads(STATE_PATH.read_text(encoding="utf-8"))
        return run_fix(state, only=only, apply=args.apply, state_path=STATE_PATH)
    return 0


if __name__ == "__main__":
    sys.exit(main())
