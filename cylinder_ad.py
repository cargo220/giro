#!/usr/bin/env python3
# 롤러 위 원기둥(머플러) 불량을 정상품 사진만으로 배우는 이상 탐지(PatchCore 방식). 학습·평가는 train/cylinder_train.py,
# 현장 판정은 cylinder_judge.py가 이 파일을 쓴다. 설계: docs/superpowers/specs/2026-12-10-part-vision-design.md "2단계".
#
# 흐름
#   1. 화면에서 원기둥(채도가 높은 가장 큰 색 덩어리)을 찾아 그 가운데로 crop만큼 자르고 scale배로 키운다.
#      찍힘(둘레 8 mm × 축 11 mm, 화면 약 13×18 px)이 특징 칸(stride 8 = 원래 화면 약 2.7 px) 여러 칸에 걸치게 한다.
#      찾는 영역·색 기준은 config/cylinder.json의 카메라별 값이다(조명·카메라를 바꾸면 다시 맞춘다).
#   2. yolov8n.pt 앞쪽 층(4: stride 8, 6: stride 16)의 특징을 이어 붙여 칸마다 192차원 특징을 만든다.
#   3. 칸 점수 = "가장 가까운 정상 칸"까지의 거리. 정상 칸을 두 곳에서 찾는다.
#      train  같은 종류 정상품 바퀴들에서 모은 칸(coreset으로 줄임). 위치는 보지 않는다.
#      self   지금 판정하는 원기둥의 다른 각도(±SELF_EXCL_DEG 밖) 사진의 같은 자리 근처(±SELF_WIN 칸) 칸.
#             원기둥은 돌려도 같은 모양이 비치니(ring_judge.py muffler와 같은 생각), 학습 사진과 현장 사진의 차이
#             (JPEG, 위치, 조명)를 자기 사진끼리 견주어 지운다.
#      both   두 거리 가운데 작은 값. 두 곳 어디에도 닮은 정상 칸이 없어야 높다.
#      …z     (trainz, selfz, bothz) 위 점수를 같은 바퀴 사진들의 같은 자리 점수로 정규화한 값(가운데값·MAD).
#             원기둥 끝·스테이션 가장자리처럼 어느 각도에서나 높은 자리는 내려가고, 한두 각도에서만 튀는 자리가 남는다.
#   4. 사진 점수 = 원기둥 모양(색 덩어리, 띠 구멍은 메움)을 inset만큼 줄인 칸 안 점수의 최댓값(가벼운 흐림 뒤).
#      원기둥 점수 = 사진 점수의 최댓값. 상자 귀퉁이의 배경·스테이션은 보지 않는다.
#      기준값을 넘으면 불량. 기준값은 학습 때 떼어 둔 정상 바퀴의 사진 점수로 정한다.

import json
import math
from pathlib import Path

import cv2
import numpy as np
import torch
import torch.nn.functional as F

ROOT = Path(__file__).resolve().parent
MODEL_PATH = ROOT / "models" / "cylinder_ad.pt"
CONFIG_PATH = ROOT / "config" / "cylinder.json"
YOLO_CANDIDATES = [ROOT / "models" / "yolov8n.pt", Path("/home/lee/eclipse/yolov8n.pt")]

DEFAULT_CFG = {"search": [60, 0, 320, 150], "sat_min": 90, "val_min": 60, "min_area": 1200, "min_fill": 0.45,
               "inset": [1, 2], "crop": [160, 72], "scale": 3}
STRIDE = 8                      # 층 4의 stride
FEAT_LAYERS = (4, 6)
BLUR_SIGMA = 1.0                # 칸 점수 흐림(칸 단위). 한 칸짜리 잡음보다 여러 칸에 걸친 찍힘을 높인다
SELF_EXCL_DEG = 40.0            # self 비교에서 뺄 각도 범위(±). 찍힘 둘레 약 25°가 이웃 사진에도 보이므로
SELF_WIN = (2, 3)               # self 비교에서 찾을 자리 범위 ±(행, 열) 칸
AREA_TOL = 0.25                 # 바퀴 가운데값보다 덩어리 넓이가 이만큼 넘게 다르면 가림(손·팔)으로 보고 뺀다
BOX_TOL = 0.15                  # 상자 가로·세로가 바퀴 가운데값보다 이만큼 넘게 다르면 가림으로 보고 뺀다(손이 원기둥에 붙은 장)
MOVE_PX = 6.0                   # 앞뒤 장과 상자 가운데가 이만큼 넘게 다르면 원기둥이 실제로 미끄러진 것
REV_MM = 113.1                  # 원기둥 한 바퀴의 벨트 거리
MODES = ("train", "self", "both", "trainz", "selfz", "bothz")
# 사진 점수를 같은 바퀴 사진 점수의 가운데값으로 나눈 방식. 조명 밝기·대비·초점이 바뀌어 특징 거리 전체가 커지거나
# 작아져도 비율은 거의 그대로라, 기준값이 조명에 덜 묶인다(2026-12-14 흔들기 시험). 칸 지도는 바탕 방식 것을 쓴다.
RATIO_MODES = {"selfr": "self", "bothr": "both"}


def load_config(camera="cam1", path=CONFIG_PATH):
    cfg = dict(DEFAULT_CFG)
    p = Path(path)
    if p.exists():
        cfg.update(json.loads(p.read_text(encoding="utf-8")).get(camera, {}))
    return cfg


# ---------------------------------------------------------------- 화면 → 자른 원기둥

def find_cylinder(rgb, cfg, with_mask=False):
    """원기둥 색 덩어리 (x, y, w, h, 넓이). 없으면 None. with_mask면 (상자, 띠 구멍을 메운 덩어리 모양 uint8).
    채도 sat_core 넘는 핵을 먼저 찾고, 그 둘레 grow px 안에서만 채도 sat_min까지 넓힌다. 어두운 M2 아래쪽은 잡고,
    조명이 바뀌어 채도가 조금 오른 배경(2026-12-14 옛 조명 M3)과는 붙지 않게 하려는 것이다."""
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    x0, y0, x1, y1 = cfg["search"]
    inside = np.zeros(hsv.shape[:2], bool)
    inside[y0:y1, x0:x1] = True
    val = hsv[..., 2] >= cfg["val_min"]

    def largest(mask, close=5):
        u = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        u = cv2.morphologyEx(u, cv2.MORPH_CLOSE, np.ones((close, close), np.uint8))   # 반사·어두운 쪽으로 갈린 조각을 잇는다
        n, lab, st, _ = cv2.connectedComponentsWithStats(u)
        if n < 2:
            return None, None
        k = 1 + int(np.argmax(st[1:, 4]))
        return lab == k, st[k]

    core, st = largest((hsv[..., 1] >= cfg.get("sat_core", 90)) & val & inside)
    if core is None or st[4] < cfg["min_area"] // 2:
        core, st = largest((hsv[..., 1] >= cfg["sat_min"]) & val & inside)
    if core is None:
        return None
    g = int(cfg.get("grow", 8))
    near = cv2.dilate(core.astype(np.uint8), np.ones((2 * g + 1, 2 * g + 1), np.uint8)).astype(bool)
    blobm, st = largest((hsv[..., 1] >= cfg["sat_min"]) & val & inside & near)
    if blobm is None:
        return None
    x, y, w, h, area = (int(v) for v in st)
    if area < cfg["min_area"]:
        return None
    if area < cfg.get("min_fill", 0.0) * w * h:
        # 덩어리가 상자를 조금만 채우면 원기둥이 아니다. 새 cam1(2026-12-14)에서는 빈 롤러의 노란 띠·주황빛 롤러가
        # 121×50 상자에 20~35%만 차는 덩어리로 잡혔다. 원기둥은 64~67%를 채운다.
        return None
    box = (x, y, w, h, area)
    if not with_mask:
        return box
    blob = cv2.morphologyEx(blobm.astype(np.uint8), cv2.MORPH_CLOSE,
                            cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15)))
    return box, blob


def grid_size(cfg):
    cw, ch = cfg["crop"]
    return ch * cfg["scale"] // STRIDE, cw * cfg["scale"] // STRIDE


def crop(rgb, box, cfg, blob=None, frac=False):
    """원기둥 가운데로 자르고 키운다. (자른 그림 H×W×3, 특징 칸에서의 원기둥 상자 (r0, r1, c0, c1),
    특징 칸에서의 원기둥 모양 (gh, gw) bool — blob이 없으면 상자로 대신한다)."""
    cw, ch = cfg["crop"]
    sc = cfg["scale"]
    x, y, w, h, _ = box
    cx, cy = x + w / 2.0, y + h / 2.0
    H, W = rgb.shape[:2]
    left = int(round(min(max(cx - cw / 2.0, 0), W - cw)))
    top = int(round(min(max(cy - ch / 2.0, 0), H - ch)))
    img = rgb[top:top + ch, left:left + cw]
    img = cv2.resize(img, (cw * sc, ch * sc), interpolation=cv2.INTER_CUBIC)
    s = sc / STRIDE
    gh, gw = grid_size(cfg)
    r0, r1 = int(math.floor((y - top) * s)), int(math.ceil((y + h - top) * s))
    c0, c1 = int(math.floor((x - left) * s)), int(math.ceil((x + w - left) * s))
    gbox = (max(r0, 0), min(r1, gh), max(c0, 0), min(c1, gw))
    if blob is None:
        shape = box_mask([gbox], (gh, gw))[0]
    else:
        f = cv2.resize(blob[top:top + ch, left:left + cw].astype(np.float32), (gw, gh), interpolation=cv2.INTER_AREA)
        shape = f if frac else f >= 0.75                            # 칸의 3/4 넘게 원기둥이면 원기둥 칸
    return img, gbox, shape


def box_mask(boxes, grid, grow=(0, 0)):
    """(N, gh, gw) 참/거짓. 상자를 grow(행, 열)칸 넓힌다(음수면 줄인다)."""
    gh, gw = grid
    gr, gc = grow
    m = np.zeros((len(boxes), gh, gw), bool)
    for i, (r0, r1, c0, c1) in enumerate(boxes):
        m[i, max(r0 - gr, 0):min(r1 + gr, gh), max(c0 - gc, 0):min(c1 + gc, gw)] = True
    return m


def grow_masks(shapes, grow):
    """원기둥 모양들 (N, gh, gw)을 grow(행, 열)칸 넓히거나(양수) 줄인다(음수)."""
    gr, gc = grow
    out = []
    for m in shapes:
        u = m.astype(np.uint8)
        if gr > 0 or gc > 0:
            u = cv2.dilate(u, np.ones((2 * max(gr, 0) + 1, 2 * max(gc, 0) + 1), np.uint8))
        if gr < 0 or gc < 0:
            u = cv2.erode(u, np.ones((2 * max(-gr, 0) + 1, 2 * max(-gc, 0) + 1), np.uint8),
                          borderType=cv2.BORDER_CONSTANT, borderValue=0)
        out.append(u.astype(bool))
    return np.stack(out)


def prepare(frames, cfg, smooth=5):
    """frames: [{"rgb", "angle", ...}] (찍은 순서). 원기둥을 못 찾거나 가려진 사진은 빼고
    (남은 frames, 자른 그림들, 원기둥 모양들 (N, gh, gw), 뺀 것). frames에는 "box"(원래 화면 상자)를 붙인다.
    - 자르는 가운데는 앞뒤 smooth장 상자 가운데의 가운데값이다(한 장의 색 덩어리가 흔들려도 자리가 튀지 않는다).
      그 값에서 MOVE_PX 넘게 떨어진 장은 원기둥이 실제로 미끄러진 것으로 보고 그 장의 자리를 쓴다(옛 M3 첫 장).
    - 덩어리 넓이(AREA_TOL)나 상자 가로·세로(BOX_TOL)가 바퀴 가운데값에서 벗어난 장은 가림(손·팔)으로 보고 뺀다.
    - 원기둥 모양은 바퀴 전체 사진의 가운데값으로 하나를 쓴다(어두운 쪽이 덜 잡힌 장이 있어도 같은 칸을 본다)."""
    found, dropped = [], []
    for fr in frames:
        r = find_cylinder(fr["rgb"], cfg, with_mask=True)
        if r is None:
            dropped.append((fr.get("name"), "원기둥 없음"))
        else:
            found.append((fr, r[0], r[1]))
    empty = np.zeros((0,) + grid_size(cfg), bool)
    if not found:
        return [], [], empty, dropped
    med = float(np.median([b[4] for _, b, _ in found]))
    mw = float(np.median([b[2] for _, b, _ in found]))
    mh = float(np.median([b[3] for _, b, _ in found]))
    ok = []
    for fr, box, blob in found:
        if abs(box[4] - med) > AREA_TOL * med:
            dropped.append((fr.get("name"), "덩어리 넓이 %d (가운데값 %.0f): 가림" % (box[4], med)))
        elif abs(box[2] - mw) > BOX_TOL * mw or abs(box[3] - mh) > BOX_TOL * mh:
            dropped.append((fr.get("name"), "상자 %d×%d (가운데값 %.0f×%.0f): 가림" % (box[2], box[3], mw, mh)))
        else:
            ok.append((fr, box, blob))
    if not ok:
        return [], [], empty, dropped
    cen = np.array([[b[0] + b[2] / 2.0, b[1] + b[3] / 2.0] for _, b, _ in ok])
    half = smooth // 2
    sm = np.array([np.median(cen[max(i - half, 0):i + half + 1], 0) for i in range(len(cen))])
    moved = np.hypot(*(cen - sm).T) > MOVE_PX                       # 실제로 미끄러진 장은 그 장의 자리를 쓴다
    sm[moved] = cen[moved]
    keep, crops, fracs = [], [], []
    for (fr, box, blob), (cx, cy) in zip(ok, sm):
        w, h = box[2], box[3]
        cbox = (int(round(cx - w / 2.0)), int(round(cy - h / 2.0)), w, h, box[4])
        img, _, frac = crop(fr["rgb"], cbox, cfg, blob, frac=True)
        keep.append(dict(fr, box=box))
        crops.append(img)
        fracs.append(frac)
    shape = np.median(np.stack(fracs), 0) >= 0.75
    return keep, crops, np.repeat(shape[None], len(keep), 0), dropped


# ---------------------------------------------------------------- 특징

def find_yolo(path=None):
    for p in ([Path(path)] if path else []) + YOLO_CANDIDATES:
        if p.exists():
            return p
    raise SystemExit("yolov8n.pt를 찾지 못했다: %s" % ", ".join(str(p) for p in YOLO_CANDIDATES))


class Backbone(torch.nn.Module):
    """yolov8n 앞쪽 층. 층 4(stride 8, 64채널)와 층 6(stride 16, 128채널)을 3×3 평균으로 이웃을 섞어 이어 붙인다.
    yolov8n.pt를 풀려면 ultralytics가 깔려 있어야 한다(현장 PC 8.4, 3301 8.4.95)."""

    def __init__(self, yolo_pt=None):
        super().__init__()
        ck = torch.load(str(find_yolo(yolo_pt)), map_location="cpu", weights_only=False)
        self.layers = ck["model"].float().eval().model[:max(FEAT_LAYERS) + 1]
        for p in self.parameters():
            p.requires_grad_(False)

    @torch.no_grad()
    def forward(self, x):
        outs = []
        for i, layer in enumerate(self.layers):
            x = layer(x)
            if i in FEAT_LAYERS:
                outs.append(F.avg_pool2d(x, 3, 1, 1))
        size = outs[0].shape[-2:]
        return torch.cat([outs[0]] + [F.interpolate(o, size=size, mode="bilinear", align_corners=False)
                                      for o in outs[1:]], 1)


@torch.no_grad()
def features(backbone, crops, device="cpu", batch=16):
    """자른 그림들 → (N, C, gh, gw) float32 (CPU)."""
    out = []
    for i in range(0, len(crops), batch):
        x = torch.from_numpy(np.stack(crops[i:i + batch])).to(device).permute(0, 3, 1, 2).float() / 255.0
        out.append(backbone(x).float().cpu())
    return torch.cat(out)


# ---------------------------------------------------------------- 정상 칸과의 거리

@torch.no_grad()
def coreset(x, n, device="cpu", seed=0):
    """탐욕 k-center로 x(M, C)에서 n개를 고른다(PatchCore). 무작위 사영 128차원으로 거리를 잰다."""
    if n >= len(x):
        return x
    g = torch.Generator().manual_seed(seed)
    proj = torch.randn(x.shape[1], 128, generator=g) / math.sqrt(128)
    z = (x @ proj).to(device)
    sel = [int(torch.randint(len(x), (1,), generator=g))]
    dmin = torch.cdist(z, z[sel]).squeeze(1)
    for _ in range(n - 1):
        k = int(torch.argmax(dmin))
        sel.append(k)
        dmin = torch.minimum(dmin, torch.cdist(z, z[k:k + 1]).squeeze(1))
    return x[torch.tensor(sel)]


@torch.no_grad()
def bank_distance(feat, bank, mask=None, device="cpu", chunk=4096):
    """feat (N, C, gh, gw), bank (M, C) → (N, gh, gw) 가장 가까운 정상 칸까지 거리. mask (N, gh, gw)면 그 칸만 잰다(나머지 0)."""
    N, C, gh, gw = feat.shape
    q = feat.permute(0, 2, 3, 1).reshape(-1, C)
    sel = None if mask is None else torch.from_numpy(np.asarray(mask)).reshape(-1)
    if sel is not None:
        q = q[sel]
    b = bank.to(device)
    out = []
    for i in range(0, len(q), chunk):
        out.append(torch.cdist(q[i:i + chunk].to(device), b).min(1).values.cpu())
    d = torch.cat(out) if out else torch.zeros(0)
    if sel is None:
        return d.reshape(N, gh, gw)
    full = torch.zeros(N * gh * gw)
    full[sel] = d
    return full.reshape(N, gh, gw)


def angle_gap(a, b):
    d = abs(a - b) % 360.0
    return min(d, 360.0 - d)


@torch.no_grad()
def self_distance(feat, angles, region=None, excl=SELF_EXCL_DEG, win=SELF_WIN, device="cpu", chunk=48):
    """사진마다 각도가 ±excl 밖인 같은 원기둥 사진들의 같은 자리 근처(±win 칸) 칸 가운데 가장 가까운 거리.
    참고 사진이 없으면 inf. region=(r0, r1, c0, c1)이면 그 칸만 계산한다(나머지 inf).
    자리마다 (사진 N개) × (사진 N개 × 창 K칸) 거리를 행렬곱 한 번으로 잰다."""
    N, C, gh, gw = feat.shape
    out = torch.full((N, gh, gw), float("inf"))
    dy, dx = win
    r0, r1, c0, c1 = (0, gh, 0, gw) if region is None else region
    allowed = torch.tensor([[j != i and angle_gap(angles[i], angles[j]) > excl for j in range(N)] for i in range(N)])
    if not allowed.any():
        return out
    f = feat.to(device)
    flat = f.reshape(N, C, gh * gw)
    sq = (flat ** 2).sum(1)                                         # (N, gh*gw)
    rr, cc = torch.meshgrid(torch.arange(r0, r1), torch.arange(c0, c1), indexing="ij")
    pos = (rr * gw + cc).reshape(-1)                                # 잴 자리
    oy, ox = torch.meshgrid(torch.arange(-dy, dy + 1), torch.arange(-dx, dx + 1), indexing="ij")
    nr = (rr.reshape(-1, 1) + oy.reshape(1, -1)).clamp(0, gh - 1)
    nc = (cc.reshape(-1, 1) + ox.reshape(1, -1)).clamp(0, gw - 1)
    nb = nr * gw + nc                                               # (P, K) 창 안 자리
    K = nb.shape[1]
    bad = (~allowed).to(device)
    res = []
    for a in range(0, len(pos), chunk):
        p = pos[a:a + chunk].to(device)
        q = nb[a:a + chunk].to(device)
        Pc = len(p)
        Q = flat[:, :, p].permute(2, 0, 1)                          # (Pc, N, C)
        R = flat[:, :, q.reshape(-1)].reshape(N, C, Pc, K).permute(2, 0, 3, 1).reshape(Pc, N * K, C)
        d2 = sq[:, p].T[:, :, None] + sq[:, q.reshape(-1)].reshape(N, Pc, K).permute(1, 0, 2).reshape(Pc, 1, N * K) \
            - 2 * torch.bmm(Q, R.transpose(1, 2))                   # (Pc, N, N*K)
        d2 = d2.reshape(Pc, N, N, K).amin(-1)                       # (Pc, 질문 사진, 참고 사진)
        d2 = d2.masked_fill(bad[None], float("inf"))
        res.append(d2.amin(-1).clamp_min(0).sqrt().cpu())          # (Pc, N)
    d = torch.cat(res).T                                            # (N, P)
    out[:, r0:r1, c0:c1] = d.reshape(N, r1 - r0, c1 - c0)
    return out


def blur(maps, sigma=BLUR_SIGMA):
    if sigma <= 0:
        return maps
    k = int(2 * math.ceil(2 * sigma) + 1)
    x = torch.arange(k, dtype=torch.float32) - k // 2
    g = torch.exp(-x ** 2 / (2 * sigma ** 2))
    g = g / g.sum()
    m = maps[:, None]
    m = F.conv2d(F.pad(m, (k // 2, k // 2, 0, 0), mode="replicate"), g.view(1, 1, 1, k))
    m = F.conv2d(F.pad(m, (0, 0, k // 2, k // 2), mode="replicate"), g.view(1, 1, k, 1))
    return m[:, 0]


def zscore(maps, mask):
    """같은 바퀴 사진들의 같은 자리 점수로 정규화. 흩어짐의 바닥은 상자 안 흩어짐의 가운데값."""
    med = maps.median(0).values
    mad = (maps - med).abs().median(0).values * 1.4826
    region = torch.from_numpy(mask.any(0))
    floor = float(mad[region].median()) if region.any() else float(mad.median())
    return (maps - med) / mad.clamp_min(max(floor, 1e-6))


def score_maps(feat, angles, shapes, cfg, bank=None, modes=MODES, device="cpu"):
    """방식마다 흐린 칸 점수 지도 (N, gh, gw)와 점수를 볼 칸(원기둥 모양을 inset만큼 줄인 것).
    bank가 없으면 train·both 계열은 빠진다."""
    inner = grow_masks(shapes, (-cfg["inset"][0], -cfg["inset"][1]))
    any_r, any_c = np.nonzero(inner.any((0, 2)))[0], np.nonzero(inner.any((0, 1)))[0]
    region = None if not len(any_r) else (int(any_r.min()), int(any_r.max()) + 1, int(any_c.min()), int(any_c.max()) + 1)
    near = grow_masks(inner, (2, 2))                                # 흐림이 닿는 만큼
    raw = {}
    need = set(m.rstrip("z") for m in modes)
    if "self" in need or "both" in need:
        raw["self"] = self_distance(feat, angles, region, device=device)
    if bank is not None and ("train" in need or "both" in need):
        raw["train"] = bank_distance(feat, bank, near, device=device)
    if "train" in raw and "self" in raw:
        raw["both"] = torch.minimum(raw["train"], raw["self"])
    out = {}
    for m in modes:
        base = m.rstrip("z")
        if base not in raw:
            continue
        b = blur(raw[base].nan_to_num(posinf=0.0))
        out[m] = zscore(b, inner) if m.endswith("z") else b
    return out, inner


def turn_ratio(scores):
    """사진 점수 / 같은 바퀴 사진 점수의 가운데값."""
    scores = np.asarray(scores, float)
    return scores / max(float(np.median(scores)), 1e-6)


def frame_scores(m, inner):
    """칸 점수 지도 (N, gh, gw) → 사진마다 (안쪽 상자 최댓값, 그 칸 (행, 열))."""
    mask = torch.from_numpy(inner)
    v = torch.where(mask, m, torch.full_like(m, -1e9)).reshape(len(m), -1)
    best, idx = v.max(1)
    gw = m.shape[2]
    return best.numpy(), [(int(k) // gw, int(k) % gw) for k in idx]


def heat_png(path, crop_img, m, shape, inset):
    """자른 그림(위)과 칸 점수 열지도(아래)를 한 장으로 남긴다. 흰 선은 점수를 본 칸(원기둥 모양을 inset만큼 줄인 것)."""
    m = m.numpy() if hasattr(m, "numpy") else np.asarray(m)
    H, W = crop_img.shape[:2]
    h = cv2.resize(m.astype(np.float32), (W, H), interpolation=cv2.INTER_NEAREST)
    lo, hi = float(np.percentile(h, 5)), float(h.max())
    h = np.clip((h - lo) / max(hi - lo, 1e-6) * 255, 0, 255).astype(np.uint8)
    bgr = cv2.cvtColor(crop_img, cv2.COLOR_RGB2BGR)
    inner = grow_masks(shape[None], (-inset[0], -inset[1]))[0].astype(np.uint8)
    big = cv2.resize(inner, (W, H), interpolation=cv2.INTER_NEAREST)
    cs, _ = cv2.findContours(big, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    over = cv2.addWeighted(bgr, 0.5, cv2.applyColorMap(h, cv2.COLORMAP_JET), 0.5, 0)
    for img in (bgr, over):
        cv2.drawContours(img, cs, -1, (255, 255, 255), 1)
    cv2.imwrite(str(path), np.vstack([bgr, over]))


# ---------------------------------------------------------------- 규칙 판정: 반사 띠 끊김

GAP_FRAC = 0.7          # 띠 밝기가 바퀴 가운데값의 이만큼 아래로 떨어지면 끊긴 것
GAP_BAND = 12           # 띠 자리(바퀴 가운데값 그림에서 가장 하얀 행) 위아래로 볼 행 수(키운 그림 px)
GAP_FILL = 9            # 반짝이 사이 작은 틈을 메우는 가로 폭(키운 그림 px)


def streak_gap(crops, shapes, cfg):
    """사진마다 반사 띠가 끊긴 가장 긴 구간(원래 화면 px). 띠는 세 채널이 모두 밝은(min RGB) 가로줄이다.
    기준은 같은 바퀴 사진들의 같은 열 띠 밝기 가운데값(ring_judge.py muffler의 '끊김'을 원기둥 축 방향으로 잰 것).
    Lee가 현장에서 본 NG-M1: 찍힘이 띠 밑에 오면 띠가 꺾이지 않고 가운데가 끊긴다(2026-12-14)."""
    H, W = crops[0].shape[:2]
    inner = grow_masks(shapes[:1], (-cfg["inset"][0], -cfg["inset"][1]))[0].astype(np.uint8)
    m = cv2.resize(inner, (W, H), interpolation=cv2.INTER_NEAREST).astype(bool)
    white = np.stack([c.min(2) for c in crops]).astype(np.float32) * m[None]
    med = np.median(white, 0)
    row = np.argmax(cv2.GaussianBlur(med, (1, 9), 0), 0)                  # 열마다 띠 행
    valid = (m.sum(0) > 10) & (med[row, np.arange(W)] >= 0.5 * float(med.max()))
    rr = np.clip(row[None, :] + np.arange(-GAP_BAND, GAP_BAND + 1)[:, None], 0, H - 1)   # (band, W)
    prof = white[:, rr, np.arange(W)[None, :]].max(1)                         # (N, W)
    prof = cv2.dilate(prof, np.ones((1, GAP_FILL), np.float32))
    ref = np.median(prof, 0)
    low = (prof < GAP_FRAC * ref[None]) & valid[None]
    out = []
    for i in range(len(low)):
        best = run = 0
        for v in low[i]:
            run = run + 1 if v else 0
            best = max(best, run)
        out.append(best / float(cfg["scale"]))
    return np.array(out), {"row": row, "valid": valid, "prof": prof, "ref": ref}


# ---------------------------------------------------------------- 화면 상태 확인(조명·카메라가 바뀌었는지)

# 2026-12-14 흔들기 시험(train/cylinder_robust.py)에서 판정이 버틴 범위로 정한 한계. 기준은 학습 사진(모델의 health_ref).
#   ok    아래 범위 안: 그대로 쓴다
#   warn  범위 밖이지만 판정은 버틴 범위 안쪽 끝: 판정은 내되, 정상 원기둥 한 바퀴를 다시 찍어 기준을 다시 맞춘다
#   bad   판정이 무너지는 범위: result를 unknown으로 낸다
HEALTH_LIMITS = {
    "bright": {"ok": (0.7, 1.4), "warn": (0.35, 2.2)},      # 둘레 밝기 비. 0.4~2배까지 판정이 버텼다(2배는 띠가 잘림)
    "sharp": {"ok": (0.5, 99.0), "warn": (0.12, 99.0)},    # 둘레 선명도 비. 흐림 σ1 0.35, σ1.5 0.23, σ2 0.17, σ3 0.13
    "move_px": {"ok": 12.0, "warn": 25.0},                  # 원기둥 가운데 이동(원래 화면 px). 찾는 영역 안이면 자르기가 따라간다
    "band_px": {"ok": 6.0, "warn": 12.0},                   # 원기둥 안 반사 띠 이동(원래 화면 px). 재는 값 ±8.6까지 버텼다
    "tilt_deg": {"ok": 6.0, "warn": 12.0},                  # 반사 띠 기울기 변화. ±10°까지 버텼다
    "size": {"ok": (0.85, 1.15), "warn": (0.75, 1.3)},      # 원기둥 상자 가로·세로 비. 밖이면 원기둥을 잘못 찾은 것
}
# 선명도 비가 이보다 낮으면(흐림) self 대신 selfr로 판정한다. 흔들기 시험에서 self는 흐림 σ2부터 찍힘을 놓쳤고,
# selfr(여유 1.5)는 σ3(선명도 비 0.13)까지 헛경보 없이 잡았다. 평소에는 self가 더 예민하다(합성 찍힘 17/54 대 8/54).
BLUR_SWITCH = {"self": ("selfr", 0.5), "both": ("bothr", 0.5)}


def turn_health(keep, crops, shapes, cfg):
    """한 바퀴 사진의 상태: 둘레 밝기·선명도, 원기둥 가운데 자리, 원기둥 안 반사 띠의 행(원기둥 가운데 기준)과 기울기."""
    H, W = crops[0].shape[:2]
    sc = float(cfg["scale"])
    inner = grow_masks(shapes[:1], (-cfg["inset"][0], -cfg["inset"][1]))[0].astype(np.uint8)
    m = cv2.resize(inner, (W, H), interpolation=cv2.INTER_NEAREST).astype(bool)
    # 밝기·선명도는 원기둥이 아니라 둘레(롤러 스테이션·배경)에서 잰다. 원기둥 겉면(테이프 색·결)과 떼어
    # 조명 세기와 초점만 보려는 것이다. 노란 NG-M1은 겉면 선명도가 M1의 1/16이라 겉면으로 재면 흐림으로 잘못 나온다.
    shape_px = cv2.resize(shapes[0].astype(np.uint8), (W, H), interpolation=cv2.INTER_NEAREST)
    around = ~cv2.dilate(shape_px, np.ones((int(6 * sc) + 1, int(6 * sc) + 1), np.uint8)).astype(bool)
    bright, sharp = [], []
    for c in crops:
        g = cv2.cvtColor(c, cv2.COLOR_RGB2GRAY)
        small = cv2.resize(g, (W // int(sc), H // int(sc)), interpolation=cv2.INTER_AREA)  # 원래 해상도로 되돌려 잰다
        ms = cv2.resize(around.astype(np.uint8), (small.shape[1], small.shape[0]),
                        interpolation=cv2.INTER_NEAREST).astype(bool)
        mean = float(small[ms].mean()) if ms.any() else 0.0
        bright.append(mean)
        lap = cv2.Laplacian(small.astype(np.float32) / max(mean, 1.0), cv2.CV_32F)   # 밝기로 나눠 밝기와 떼어 놓는다
        sharp.append(float(lap[ms].var()) * 1e4 if ms.any() else 0.0)
    cen = np.array([[b[0] + b[2] / 2.0, b[1] + b[3] / 2.0] for b in (f["box"] for f in keep)])
    white = np.median(np.stack([c.min(2) for c in crops]).astype(np.float32), 0) * m
    row = np.argmax(cv2.GaussianBlur(white, (1, 9), 0), 0).astype(float)
    cols = np.nonzero((m.sum(0) > 10) & (white.max(0) >= 0.5 * float(white.max() or 1)))[0]
    band_row, tilt = None, None
    if len(cols) >= 10:
        k, b = np.polyfit(cols, row[cols], 1)
        res = np.abs(row[cols] - (k * cols + b))
        good = res <= max(np.percentile(res, 70), 3)                # 반짝이에 끌린 열은 빼고 다시 맞춘다
        if good.sum() >= 10:
            k, b = np.polyfit(cols[good], row[cols][good], 1)
        band_row = float((k * (W / 2.0) + b) / sc)                  # 자른 그림 가운데 열에서 띠 행(원래 화면 px)
        tilt = float(np.degrees(np.arctan(k)))
    wh = np.array([[f["box"][2], f["box"][3]] for f in keep], float)
    return {"bright": float(np.median(bright)), "sharp": float(np.median(sharp)),
            "cx": float(np.median(cen[:, 0])), "cy": float(np.median(cen[:, 1])),
            "w": float(np.median(wh[:, 0])), "h": float(np.median(wh[:, 1])),
            "band_row": band_row, "tilt_deg": tilt, "frames": len(keep)}


def health_check(h, ref, limits=HEALTH_LIMITS):
    """기준(ref, 같은 꼴의 사전)과 견준 값과 판정 {"status": ok|warn|bad, "why": [...], 값들}."""
    out = {"status": "ok", "why": []}
    rank = {"ok": 0, "warn": 1, "bad": 2}

    def put(name, value, level, text):
        out[name] = None if value is None else round(float(value), 3)
        if level != "ok":
            out["why"].append("%s %s" % (text, "범위 밖(다시 맞춤)" if level == "warn" else "판정 못 믿음"))
        if rank[level] > rank[out["status"]]:
            out["status"] = level

    def ratio_level(v, lim):
        lo, hi = lim["ok"]
        wlo, whi = lim["warn"]
        return "ok" if lo <= v <= hi else ("warn" if wlo <= v <= whi else "bad")

    def abs_level(v, lim):
        return "ok" if v <= lim["ok"] else ("warn" if v <= lim["warn"] else "bad")

    if not ref:
        out["why"].append("모델에 기준 화면 값이 없다")
        return out
    for key in ("bright", "sharp"):
        if ref.get(key):
            v = h[key] / ref[key]
            put(key + "_ratio", v, ratio_level(v, limits[key]), "%s 비 %.2f" % ({"bright": "밝기", "sharp": "선명도"}[key], v))
    for key, text in (("w", "가로"), ("h", "세로")):
        if ref.get(key) and h.get(key):
            v = h[key] / ref[key]
            put("size_%s_ratio" % key, v, ratio_level(v, limits["size"]), "원기둥 상자 %s 비 %.2f" % (text, v))
    mv = float(np.hypot(h["cx"] - ref["cx"], h["cy"] - ref["cy"]))
    put("move_px", mv, abs_level(mv, limits["move_px"]), "원기둥 자리 %.1f px 이동" % mv)
    if h.get("band_row") is not None and ref.get("band_row") is not None:
        d = h["band_row"] - ref["band_row"]
        put("band_px", d, abs_level(abs(d), limits["band_px"]), "반사 띠 %+.1f px 이동" % d)
    if h.get("tilt_deg") is not None and ref.get("tilt_deg") is not None:
        d = h["tilt_deg"] - ref["tilt_deg"]
        put("tilt_deg", d, abs_level(abs(d), limits["tilt_deg"]), "반사 띠 기울기 %+.1f°" % d)
    return out


FIND_KEYS = ("search", "sat_core", "sat_min", "val_min", "grow", "min_area", "min_fill", "inset")   # 다시 학습하지 않고 바꿔도 되는 찾기 값


def judge_cfg(model, camera="cam1", config_path=CONFIG_PATH):
    """판정에 쓸 설정: 모델 값(crop·scale은 정상 칸 모음과 묶여 있다) 위에 지금 config의 찾기 값(FIND_KEYS)을 덮는다."""
    cfg = dict(model["cfg"])
    over = load_config(camera, config_path)
    for k in FIND_KEYS:
        if k in over:
            cfg[k] = over[k]
    return cfg


def health_for(frames, model, part_type=None, camera="cam1", config_path=CONFIG_PATH):
    """원기둥 한 바퀴 사진(frames: read_inspect_dir·read_dataset_dir의 한 바퀴)의 화면 상태를 판정과 같은 길로 잰다.
    (health_check 결과, turn_health 값 또는 None). 보정 세션(light-calib)이 같은 규칙을 쓰려고 부른다.
    part_type이 없거나 모델에 그 종류 기준이 없으면 모든 정상 종류의 가운데값(_all)과 견준다."""
    cfg = judge_cfg(model, camera, config_path)
    keep, crops, shapes, _ = prepare(frames, cfg)
    if len(keep) < 8:
        return {"status": "bad", "why": ["원기둥을 찾은 장이 %d장뿐(8장 넘게 있어야 한다)" % len(keep)]}, None
    h = turn_health(keep, crops, shapes, cfg)
    href = model.get("health_ref") or {}
    return health_check(h, href.get(part_type) or href.get("_all")), h


def health_ref(healths):
    """여러 바퀴의 상태 → 기준(가운데값)."""
    keys = ("bright", "sharp", "cx", "cy", "w", "h", "band_row", "tilt_deg")
    return {k: float(np.median([h[k] for h in healths if h.get(k) is not None]))
            for k in keys if any(h.get(k) is not None for h in healths)}


# ---------------------------------------------------------------- 모델 파일

def save_model(path, banks, thresholds, cfg, info, default_mode, colors=None, health=None):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    torch.save({"banks": {k: v.half() for k, v in banks.items()}, "thresholds": thresholds, "info": info,
                "cfg": cfg, "params": params(), "default_mode": default_mode, "colors": colors or {},
                "health_ref": health or {}}, str(path))


def load_model(path=MODEL_PATH):
    ck = torch.load(str(path), map_location="cpu", weights_only=False)
    ck["banks"] = {k: v.float() for k, v in ck["banks"].items()}
    return ck


def params():
    return {"STRIDE": STRIDE, "FEAT_LAYERS": FEAT_LAYERS, "BLUR_SIGMA": BLUR_SIGMA, "SELF_EXCL_DEG": SELF_EXCL_DEG,
            "SELF_WIN": SELF_WIN, "AREA_TOL": AREA_TOL, "BOX_TOL": BOX_TOL, "MOVE_PX": MOVE_PX}


# ---------------------------------------------------------------- 사진 읽기

def load_rgb(path):
    bgr = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if bgr is None:
        raise SystemExit("그림을 읽지 못했다: %s" % path)
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


def read_inspect_dir(folder, rev_mm=None):
    """inspect_record.py 폴더(frame-*.png + meta.jsonl) → frames. 각도는 벨트 위치 d로 다시 센다(0~360).
    rev_mm은 원기둥 한 바퀴의 벨트 거리(라인 설정 rev_mm). 없으면 REV_MM."""
    rev_mm = REV_MM if rev_mm is None else float(rev_mm)
    folder = Path(folder)
    metas = {}
    mpath = folder / "meta.jsonl"
    if mpath.exists():
        for line in mpath.read_text(encoding="utf-8").splitlines():
            if line.strip():
                m = json.loads(line)
                metas[m["file"]] = m
    files = sorted(folder.glob("frame-*.png"))
    if not files:
        raise SystemExit("frame-*.png가 없다: %s" % folder)
    if metas:
        # 사진 도구는 그림을 쓴 뒤 meta를 적는다. 아직 meta가 없는 장(쓰는 중)에 각도를 지어 넣지 않는다
        files = [f for f in files if f.name in metas]
    d0 = None
    frames = []
    for i, f in enumerate(files):
        m = metas.get(f.name, {})
        d = m.get("d")
        bgr = cv2.imread(str(f), cv2.IMREAD_COLOR)
        if bgr is None:
            continue                    # 읽다 만 그림은 뺀다(판정이 장 수·빈 각도로 다룬다)
        if d is not None and d0 is None:
            d0 = d
        if d is not None:
            ang = ((d - d0) / rev_mm * 360.0) % 360.0
        else:
            ang = float(m.get("angle_deg", i * 360.0 / len(files)))
        frames.append({"name": f.name, "path": str(f), "rgb": cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), "angle": ang,
                       "d": d})
    return frames


def read_dataset_dir(folder, gap_sec=300):
    """dataset/frames/<부품> 폴더(capture_dataset.py) → 바퀴별 frames 목록. 각도는 바퀴 첫 장부터의 belt_mm로 센다.
    벨트가 움직이지 않았는데 다시 찍힌 장은 둘 가운데 하나다.
      - 다음 장의 각도 라벨이 처음부터 다시 시작하면(345 → 0) 원기둥을 다시 얹은 것: 이 장부터 새 바퀴.
      - 라벨이 이어지면 멈췄다 이어 찍은 것: 이 장(같은 자리 두 번째 장)은 뺀다.
    gap_sec초 넘게 쉰 곳도 나눈다. 한 바퀴를 조금 넘겨 이어 돈 장은 그 바퀴에 남긴다(같은 각도를 두 번 본 것)."""
    import datetime as dt
    folder = Path(folder)
    rows = []
    for j in sorted(folder.glob("*.json")):
        meta = json.loads(j.read_text(encoding="utf-8"))
        png = j.with_suffix(".png")
        if not png.exists():
            continue
        t = dt.datetime.fromisoformat(meta["time"]).timestamp()
        rows.append((t, png, meta))
    rows.sort(key=lambda r: r[0])

    def lab(meta):
        return float((meta.get("label") or {}).get("angle_deg") or 0.0)

    turns, cur = [], []
    for k, (t, png, meta) in enumerate(rows):
        if cur:
            lt, _, lmeta = cur[-1]
            same_spot = meta.get("belt_mm") is not None and meta.get("belt_mm") == lmeta.get("belt_mm")
            restart = k + 1 < len(rows) and lab(rows[k + 1][2]) < lab(meta)
            if t - lt > gap_sec or (same_spot and restart):
                turns.append(cur)
                cur = []
            elif same_spot:
                continue
        cur.append((t, png, meta))
    if cur:
        turns.append(cur)
    out = []
    for turn in turns:
        b0 = turn[0][2].get("belt_mm")
        frames = []
        for t, png, meta in turn:
            b = meta.get("belt_mm")
            if b is not None and b0 is not None:
                ang = abs(b - b0) / REV_MM * 360.0 % 360.0
            else:
                ang = float(meta["label"].get("angle_deg") or 0.0)
            frames.append({"name": png.name, "path": str(png), "rgb": load_rgb(png), "angle": ang,
                           "label": meta.get("label", {}), "part": meta.get("part_id"),
                           "camera": meta.get("camera")})
        out.append(frames)
    return out


def read_any(folder, rev_mm=None):
    """판정용: inspect 폴더면 한 바퀴, dataset 부품 폴더면 바퀴들. [(이름, frames)].
    rev_mm은 inspect 폴더의 각도에만 쓴다(촬영 도구 바퀴는 학습과 같게 REV_MM)."""
    folder = Path(folder)
    if any(folder.glob("frame-*.png")):
        return [(folder.name, read_inspect_dir(folder, rev_mm))]
    turns = read_dataset_dir(folder)
    if not turns:
        raise SystemExit("사진이 없다: %s (frame-*.png 또는 capture_dataset의 *.png + *.json)" % folder)
    return [("%s#%d" % (folder.name, k), fr) for k, fr in enumerate(turns)]
