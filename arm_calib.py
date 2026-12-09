# 카메라 픽셀(u, v)을 팔 좌표(X, Y)로 바꾸는 평면 보정이다. calib_arm.py가 점을 모아 맞추고,
# 팔로 물건을 집는 쪽은 pixel_to_arm()으로 바꿔 쓴다.
#
# 물건은 벨트 윗면 위에 있고 카메라는 그 평면을 내려다본다. 그래서 픽셀과 팔 좌표 사이는 평면 하나의
# 변환으로 풀린다. 높이(Z)는 이 변환에 넣지 않고 따로 정한다.
#   닮음꼴     점 2개부터. 회전·고른 크기·이동만(거울상 포함). 카메라가 벨트를 똑바로 내려다보면 이것으로 맞는다.
#              점이 거의 한 줄로 늘어서도 선다. 큰 물건(머플러)은 틀 안에서 한 방향으로만 옮길 수 있어서 넣었다
#   아핀       점 3개부터. 가로세로 크기가 다르거나 기울어진 것까지. 점이 한 줄이면 서지 않는다
#   호모그래피 점 4개부터. 카메라가 비스듬히 볼 때 생기는 원근까지 푼다
# 방식마다 한 점씩 빼고 맞춰 본 오차(LOO)를 재서 가장 작은 쪽을 고른다(호모그래피는 점 6개부터 후보).
# 맞춘 점의 오차는 늘 작게 나와서, 처음 보는 자리에서의 오차는 한 점씩 빼고 맞춘 값으로 본다.
# 렌즈가 넓은 각이라 화면 가장자리는 휜다. 가장자리 오차가 크면 보정 점과 쓰는 범위를 가운데로 좁힌다.
#
# 파일은 config/calib-<팔>-<카메라>.json이다. 부품을 나누면 calib-<팔>-<카메라>-<부품>.json이다.
# 모은 점과 맞춘 결과를 같이 둔다. 카메라가 위에서 보니 같은 픽셀이라도 물건 윗면 높이가 다르면 팔 X·Y가
# 달라진다. 그래서 집는 높이가 다른 부품(원기둥, 다각형)은 부품마다 따로 보정한다.

import json
from datetime import datetime
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
MIN_POINTS = {"similarity": 2, "affine": 3, "homography": 4}
# 보정 결과를 내는 최소 점 수. 한 점씩 빼고 맞춰 볼 수 있어야 오차를 믿을 수 있어 닮음꼴도 3개부터 낸다.
MIN_FIT_POINTS = 3
# 보정한 점들을 감싼 사각형에서 이만큼(mm) 밖까지만 믿는다. 그보다 밖은 변환이 맞는지 모른다.
TRUST_MARGIN_MM = 20.0


def calib_path(arm, camera, part=""):
    """보정 파일. 집는 높이가 다른 부품(원기둥, 다각형)은 part로 파일을 나눈다. 높이마다 변환이 달라서다."""
    suffix = "-" + part if part else ""
    return ROOT / "config" / ("calib-%s-%s%s.json" % (arm, camera, suffix))


def fit(kind, px, xy):
    """px(N×2 픽셀)를 xy(N×2 팔 좌표)로 보내는 3×3 행렬. 아핀은 마지막 줄이 0 0 1이다."""
    px, xy = np.asarray(px, float), np.asarray(xy, float)
    if len(px) < MIN_POINTS[kind]:
        raise ValueError("%s는 점이 %d개 이상 필요하다" % (kind, MIN_POINTS[kind]))
    if kind == "similarity":
        return _fit_similarity(px, xy)
    if kind == "affine":
        a = np.column_stack([px, np.ones(len(px))])
        coef, *_ = np.linalg.lstsq(a, xy, rcond=None)
        return np.vstack([coef.T, [0.0, 0.0, 1.0]])
    # 호모그래피는 좌표를 가운데 0, 크기 1 근처로 옮겨 풀어야 수치가 흔들리지 않는다(정규화 DLT).
    tp, tx = _norm(px), _norm(xy)
    p = _apply(tp, px)
    q = _apply(tx, xy)
    rows = []
    for (u, v), (x, y) in zip(p, q):
        rows.append([-u, -v, -1, 0, 0, 0, x * u, x * v, x])
        rows.append([0, 0, 0, -u, -v, -1, y * u, y * v, y])
    _, _, vt = np.linalg.svd(np.array(rows))
    h = vt[-1].reshape(3, 3)
    h = np.linalg.inv(tx) @ h @ tp
    return h / h[2, 2]


def _fit_similarity(px, xy):
    """x = a·u − s·b·v + tx, y = b·u + s·a·v + ty. s = +1이면 돌리기만, −1이면 거울상이다.
    화면 좌표(아래가 +v)와 팔 좌표는 손잡이 방향이 다를 수 있어 둘 다 맞춰 보고 오차가 작은 쪽을 쓴다."""
    best = None
    for s in (1.0, -1.0):
        rows, rhs = [], []
        for (u, v), (x, y) in zip(px, xy):
            rows.append([u, -s * v, 1.0, 0.0])
            rhs.append(x)
            rows.append([s * v, u, 0.0, 1.0])
            rhs.append(y)
        (a, b, tx, ty), *_ = np.linalg.lstsq(np.array(rows), np.array(rhs), rcond=None)
        m = np.array([[a, -s * b, tx], [b, s * a, ty], [0.0, 0.0, 1.0]])
        err = float(np.sum(errors(m, px, xy) ** 2))
        if best is None or err < best[0]:
            best = (err, m)
    return best[1]


def _norm(pts):
    pts = np.asarray(pts, float)
    c = pts.mean(axis=0)
    s = np.sqrt(2) / max(np.mean(np.linalg.norm(pts - c, axis=1)), 1e-9)
    return np.array([[s, 0, -s * c[0]], [0, s, -s * c[1]], [0, 0, 1]])


def _apply(m, pts):
    pts = np.asarray(pts, float)
    h = np.column_stack([pts, np.ones(len(pts))]) @ np.asarray(m, float).T
    return h[:, :2] / h[:, 2:3]


def errors(m, px, xy):
    """점마다 맞춘 식이 팔 좌표에서 몇 mm 어긋나는지."""
    return np.linalg.norm(_apply(m, px) - np.asarray(xy, float), axis=1)


def loo_errors(kind, px, xy):
    """한 점씩 빼고 맞춘 식으로 그 점을 맞혀 본 오차. 처음 보는 자리에서의 오차에 가깝다."""
    px, xy = np.asarray(px, float), np.asarray(xy, float)
    out = []
    for i in range(len(px)):
        keep = np.arange(len(px)) != i
        if keep.sum() < MIN_POINTS[kind]:
            return None
        out.append(float(errors(fit(kind, px[keep], xy[keep]), px[i:i + 1], xy[i:i + 1])[0]))
    return np.array(out)


def choose(px, xy):
    """점 수와 한 점씩 뺀 오차로 방식을 고른다. (방식, 행렬, 맞춘 오차, 한 점씩 뺀 오차)."""
    n = len(px)
    kinds = ["similarity", "affine"] + (["homography"] if n >= 6 else [])
    best = None
    for kind in kinds:
        if n < MIN_POINTS[kind]:
            continue
        loo = loo_errors(kind, px, xy)
        score = float(np.max(loo)) if loo is not None else float("inf")
        if best is None or score < best[0]:
            best = (score, kind, loo)
    if best is None:
        return None
    _, kind, loo = best
    m = fit(kind, px, xy)
    return kind, m, errors(m, px, xy), loo


def summarize(points):
    """모은 점으로 보정 결과 사전을 만든다. 점이 모자라면 None."""
    if len(points) < MIN_FIT_POINTS:
        return None
    px = [(p["u"], p["v"]) for p in points]
    xy = [(p["x"], p["y"]) for p in points]
    got = choose(px, xy)
    if got is None:
        return None
    kind, m, err, loo = got
    xs, ys = [p["x"] for p in points], [p["y"] for p in points]
    return {
        "model": kind,
        "matrix": [[round(float(v), 9) for v in row] for row in m],
        "rms_mm": round(float(np.sqrt(np.mean(err ** 2))), 3),
        "max_mm": round(float(err.max()), 3),
        "loo_max_mm": None if loo is None else round(float(loo.max()), 3),
        "errors_mm": [round(float(e), 2) for e in err],
        "loo_mm": None if loo is None else [round(float(e), 2) for e in loo],
        # 보정할 때 팔 끝을 둔 높이. 확인 이동(o)은 이 높이로 내려간다.
        "hover_z": round(float(np.mean([p["z"] for p in points])), 2),
        "range": {"x": [min(xs), max(xs)], "y": [min(ys), max(ys)]},
    }


def load(path):
    if not path.exists():
        return None
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def save(path, arm, camera, points, part=""):
    data = {"arm": arm, "camera": camera, "part": part or None,
            "time": datetime.now().astimezone().isoformat(timespec="seconds"),
            "points": points, "fit": summarize(points)}
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
        f.write("\n")
    return data


def pixel_to_arm(calib, u, v):
    """보정 파일(사전)로 픽셀을 팔 좌표 (X, Y)로 바꾼다."""
    fitted = calib.get("fit") if "fit" in calib else calib
    if not fitted:
        raise ValueError("보정 결과가 없다. 점을 %d개 이상 모은다" % MIN_FIT_POINTS)
    x, y = _apply(fitted["matrix"], [(u, v)])[0]
    return float(x), float(y)


def trusted(calib, x, y):
    """보정한 점들이 덮은 범위(여유 포함) 안이면 True."""
    fitted = calib.get("fit") if "fit" in calib else calib
    r = fitted["range"]
    m = TRUST_MARGIN_MM
    return r["x"][0] - m <= x <= r["x"][1] + m and r["y"][0] - m <= y <= r["y"][1] + m
