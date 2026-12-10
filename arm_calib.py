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


# 점들이 옆으로 퍼진 폭(가장 좁은 방향의 표준편차, px)이 이보다 작으면 닮음꼴만 쓴다.
# 점이 거의 한 줄이면 아핀·호모그래피는 줄과 수직인 방향을 정하지 못한다. 한 점씩 뺀 오차는 줄 위의 점으로만 재니
# 작게 나와도 옆으로는 엉뚱하게 바뀐다. 2026-12-10 원기둥 한 줄(u 194~201)에서 호모그래피가 골라졌는데,
# 13 px 옆 픽셀을 벨트 방향으로 44 mm 떨어진 자리로 보냈다. 닮음꼴은 같은 픽셀을 옆으로 11 mm만 옮겼다.
MIN_SPREAD_PX = 8.0


def pixel_spread(px):
    """픽셀 점들이 가장 좁게 퍼진 방향의 표준편차(px). 점이 한 줄이면 0에 가깝다."""
    pts = np.asarray(px, float)
    if len(pts) < 2:
        return 0.0
    c = pts - pts.mean(axis=0)
    return float(np.linalg.svd(c, compute_uv=False)[-1] / np.sqrt(len(pts)))


def choose(px, xy):
    """점 수와 한 점씩 뺀 오차로 방식을 고른다. (방식, 행렬, 맞춘 오차, 한 점씩 뺀 오차).
    점이 거의 한 줄이면(MIN_SPREAD_PX) 닮음꼴만 본다."""
    n = len(px)
    kinds = ["similarity", "affine"] + (["homography"] if n >= 6 else [])
    if pixel_spread(px) < MIN_SPREAD_PX:
        kinds = ["similarity"]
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
        # 벨트로 훑기에서 벨트 방향을 잰 놓임을 지나는 벨트 방향 선. 그 놓임을 벨트 가운데에 두면 벨트 중앙선이다.
        "center_line": center_line(points),
        # 점이 옆으로 퍼진 폭(px). MIN_SPREAD_PX보다 작으면 닮음꼴만 썼다.
        "spread_px": round(pixel_spread(px), 1),
    }


# 벨트 D축 1에 벨트가 실제로 가는 거리(mm). 모터 걸음으로 정해져, 사람이 컵을 대어 잰 거리보다 훨씬 정확하다.
# 그래서 벨트로 계산하는 점은 컵으로 잰 벨트 방향의 "방향"만 쓰고, 거리는 이 값으로 계산한다.
# 2026-12-10 카메라로 견줘 봤다: 벨트 D 50에 원기둥이 화면에서 64 px 갔고, 원기둥 길이 90 mm가 117 px였다
# (0.77 mm/px) → 벨트 D 1 ≈ 0.99 mm. 같은 날 컵으로 두 번 잰 값은 1.15, 1.18이라 컵 대는 오차가 15% 넘게 들어갔다.
BELT_MM_PER_D = 1.0


def measured_belt_vector(points):
    """가장 최근에 벨트 방향을 잰 점에서, 컵으로 잰 그대로의 벨트 D 1당 팔 (X, Y) 이동. 없으면 None.
    방향을 잰 점(source "belt-dir")은 기준 점(belt_from)과 같은 놓임에서 벨트만 옮긴 뒤 사람이 컵을 대어 잡은 점이다."""
    for p in reversed(points):
        ref = p.get("belt_from")
        if p.get("source") == "belt-dir" and ref and p.get("d") is not None:
            dd = p["d"] - ref["d"]
            if abs(dd) >= 1.0:
                return ((p["x"] - ref["x"]) / dd, (p["y"] - ref["y"]) / dd)
    return None


def belt_vector(points):
    """벨트 D 1당 팔 (X, Y) 이동. 방향은 컵으로 잰 값, 거리는 BELT_MM_PER_D다. 없으면 None."""
    raw = measured_belt_vector(points)
    if raw is None:
        return None
    n = float(np.hypot(*raw))
    if n == 0:
        return None
    return (raw[0] / n * BELT_MM_PER_D, raw[1] / n * BELT_MM_PER_D)


def belt_xy(ref, vec, d):
    """기준 점 ref(x, y, d)에서 벨트가 d까지 갔을 때 부품의 팔 (X, Y)."""
    dd = d - ref["d"]
    return ref["x"] + dd * vec[0], ref["y"] + dd * vec[1]


def refresh_belt_points(points):
    """벨트로 계산한 점(source "belt")의 팔 X·Y를 지금의 belt_vector로 다시 계산한다. 바꾼 점 수를 돌려준다.
    계산 방식이 바뀌었거나(예전 파일) 벨트 방향을 다시 쟀을 때 쓴다."""
    vec = belt_vector(points)
    if vec is None:
        return 0
    changed = 0
    for p in points:
        ref = p.get("belt_from")
        if p.get("source") == "belt" and ref and p.get("d") is not None:
            x, y = belt_xy(ref, vec, p["d"])
            x, y = round(float(x), 3), round(float(y), 3)
            if abs(x - p["x"]) > 1e-3 or abs(y - p["y"]) > 1e-3:
                p["x"], p["y"] = x, y
                changed += 1
    return changed


def center_line(points):
    """벨트 방향을 잰 놓임의 기준 점을 지나 벨트 방향으로 뻗는 선 {"x", "y", "dx", "dy"}(방향은 단위벡터). 없으면 None."""
    vec = belt_vector(points)
    if vec is None:
        return None
    ref = next(p["belt_from"] for p in reversed(points)
               if p.get("source") == "belt-dir" and p.get("belt_from"))
    n = float(np.hypot(*vec))
    if n == 0:
        return None
    return {"x": round(float(ref["x"]), 3), "y": round(float(ref["y"]), 3),
            "dx": round(vec[0] / n, 6), "dy": round(vec[1] / n, 6)}


def load(path):
    if not path.exists():
        return None
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def save(path, arm, camera, points, part="", center_tol=None):
    data = {"arm": arm, "camera": camera, "part": part or None,
            "time": datetime.now().astimezone().isoformat(timespec="seconds"),
            "points": points, "fit": summarize(points)}
    if center_tol is not None:
        # 벨트 중앙 집기. 집을 때 물건 가운데를 벨트 중앙선 위로 옮겨 잡고, 이보다(mm) 많이 벗어났으면 집지 않는다.
        data["center_tol_mm"] = float(center_tol)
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


def pick_xy(calib, u, v):
    """집을 팔 (X, Y)와 물건 가운데가 벨트 중앙선에서 옆으로 벗어난 거리(mm, 부호 포함)를 돌려준다.
    보정 파일에 center_tol_mm가 없으면 픽셀을 바꾼 자리 그대로이고 거리는 None이다.
    있으면 무거운 원기둥처럼 가운데를 잡아야 하는 물건이다. 벨트 방향 위치는 카메라로 정하고, 옆 위치는
    벨트 중앙선 위로 옮겨 잡는다. center_tol_mm보다 많이 벗어났으면 ValueError(이유)."""
    x, y = pixel_to_arm(calib, u, v)
    tol = calib.get("center_tol_mm") if "fit" in calib else None
    if tol is None:
        return x, y, None
    line = (calib.get("fit") or {}).get("center_line")
    if not line:
        raise ValueError("벨트 중앙 집기인데 중앙선이 없다. calib_arm.py의 벨트로 훑기(v)로 벨트 방향을 먼저 잰다")
    px, py = x - line["x"], y - line["y"]
    along = px * line["dx"] + py * line["dy"]
    side = -px * line["dy"] + py * line["dx"]
    if abs(side) > tol:
        raise ValueError("물건 가운데가 벨트 중앙선에서 %.1f mm 벗어났다(허용 %.1f mm). 가운데를 잡아야 기울지 않으니"
                         " 벨트 가운데로 다시 놓는다" % (abs(side), tol))
    return line["x"] + along * line["dx"], line["y"] + along * line["dy"], side


def trusted(calib, x, y):
    """보정한 점들이 덮은 범위(여유 포함) 안이면 True."""
    fitted = calib.get("fit") if "fit" in calib else calib
    r = fitted["range"]
    m = TRUST_MARGIN_MM
    return r["x"][0] - m <= x <= r["x"][1] + m and r["y"][0] - m <= y <= r["y"][1] + m
