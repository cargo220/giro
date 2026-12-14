# 벨트 위 부품을 색으로 찾는다(빨강·파랑·초록·노랑). OpenMV 보드에서 돈다. camera-obj.py(밝기로 찾기)의 다음 판이다.
#
# 왜 색으로 찾나 (2026-12-10 cam1, 노출 8333 µs에서 잰 값. 게인은 24 dB로 적었지만 실제로는 0 dB였다)
#   - 영역 안 벨트 밝기가 고르지 않다. 벨트 가운데는 L 5%/50%/99% = 17/33/49, 양옆 벨트 밖 그늘은 L 2~32다.
#     밝기 기준(벨트 + 여유)은 그늘에 끌려 내려가, 여유 22 아래로는 빈 벨트가 덩어리로 잡혔다. 여유 34면 빈 벨트는
#     괜찮았지만 5_rear 패널의 얇은 다리(L 40~50)가 벨트 밝은 쪽과 겹쳐 빠졌다(본 세션 측정).
#   - 벨트는 거의 무채색이다. a 1%~99% = -5.7~3.6, b -16.2~0.4(조금 푸름), 채도 99% 16. 그늘도 채도 8 안이다.
#   - 부품은 빨강·파랑·초록·노랑 네 가지다(Lee 확인). 그래서 밝기가 아니라 "벨트 색에서 a·b가 얼마나 벗어났나"로 찾는다.
#     얇은 다리도 색은 그대로라 잡히고, 밝기만 다른 벨트 얼룩과 그늘은 색이 없어 빠진다.
#   - 보라 블럭은 쓰지 않는다. camera-ros.py의 보라 상자와 보라 전용 규칙은 가져오지 않았다.
#
# 색 상자는 벨트 색(영역의 a·b 가운데값)을 기준으로 정한다. 조명이 바뀌어 벨트 색이 옮겨 가면 상자도 따라간다.
# 벨트 색은 덩어리가 없을 때만 다시 잰다(큰 부품이 가운데값을 끌지 않게). 상자와 이름 정하기는 "# --- 색 상자" 구간이고,
# tests/test_camera_color.py가 그 구간을 떼어 PC에서 돌려 본다.
#
# 노랑은 밝아서 잘리면 색을 잃는다. 2026-12-10 cam1 왼쪽 탁자의 노랑 조각은 L 94에서 b 가운데값이 9.8뿐이었다
# (99%는 53). 벨트 위 노란 패널은 8333 µs·0 dB에서 L 95로 밝은 쪽이 잘려도 b 평균 65로 한 덩어리로 잡혔다.
# 8333 µs·0 dB가 깜빡임 없이 가장 어두운 설정이라 더 내리지 않는다. 세 채널 가운데 가장 낮은 값으로 보면 노랑 위의
# 흰 띠가 보인다. 다만 노랑·빨강에서 확인했고, 파랑·초록은 반사가 150~213이라 ring_unwrap.py의 고정 기준 200으로는 띠가 거의 안 잡힌다
# (docs/superpowers/specs/2026-12-10-camera-exposure-design.md '확인 결과').
# 게인은 게인 → 노출 → 게인 순서로 잠근다(아래 센서 잠금 주석). 밝기 조절(AUTO_GAIN)은 camera-obj.py와 같고 끈다.
#
# 줄 형식은 camera-obj.py와 같고 이름 자리에 색이 들어간다. part_shapes.py가 그대로 읽는다.
#   "BLOCKS BLUE@198,190;px=3920;w=112;h=49;rot=4;el=0.55;den=0.71;sol=0.88;conv=0.92;rnd=0.40;per=330;M=114;m=50;bx=142;by=166"
# 물건이 없으면 "BLOCKS"이다. 처음 벨트 색과 상자, 바뀐 벨트 색과 게인은 따로 줄로 남긴다.
# 카메라마다 다른 값(영역·게인 등)은 config/camera.json에서 바꿔 넣는다(camera_params.py).

import math

import sensor

# 부품을 찾는 영역 (x, y, w, h). camera-obj.py와 같다(롤러 밑 밝은 띠 아래, 세로 83 px).
OBJ_ROI = (95, 152, 182, 83)
OBJ_ROI_COLOR = (128, 128, 128)

EXPOSURE_US = 8333                 # 형광등 한 주기(전원 60 Hz → 120번/초)
GAIN_DB = 0.0                      # 실제로 쓰는 값. 이 노출에서 깜빡임 없이 가장 어둡다
RGB_GAIN_DB = (64.4, 60.0, 63.7)   # camera-obj.py·camera-capture.py와 같은 채널 게인(이 펌웨어에서는 먹히지 않는다)

# 이보다 어두운 픽셀은 색을 보지 않는다. 그늘과 검은 케이블은 a·b가 흔들려 색처럼 보일 수 있다.
L_MIN = 18
# 벨트 색에서 a나 b가 이만큼 넘게 벗어나야 부품 색이다. 벨트는 99%가 채도 16 안이었다.
CHROMA_GAP = 18
# 벨트 색을 다시 잴 간격(장), 따라갈 비율, 믿을 범위. 이 밖이면 벨트가 아닌 것을 잰 것으로 보고 버린다.
CAST_EVERY = 10
CAST_FOLLOW = 0.3
CAST_LIMIT = 25
# 이보다 작은 덩어리는 버린다. 이 거리(px) 안의 덩어리는 한 물건으로 합친다.
MIN_PIXELS = 150
MERGE_MARGIN = 6

# 밝기 조절. 값의 뜻은 camera-obj.py와 같다. 어두움 판단은 덩어리 가운데 L이 L_MIN + DARK_ROOM 아래일 때다.
AUTO_GAIN = False
GAIN_MIN_DB = 0.0
GAIN_MAX_DB = 18.0                 # 수동 게인 상한 18.3 dB(2026-12-10 실측)
GAIN_STEP_DB = 1.0
CLIP_L = 95
ROI_CLIP_P = 0.98
DARK_ROOM = 12
RELEASE_L = 10
GAIN_HOLD = 3
GAIN_SETTLE = 4

DRAW = {"BLUE": (0, 80, 255), "GREEN": (0, 220, 0), "RED": (255, 40, 40), "YELLOW": (255, 220, 0)}
# 화면(IDE로 가는 프레임)에 테두리·이름을 그릴지. 학습 모델에 넣을 화면(capture_stream.py, 라인의 종류 판단)은
# 선을 배우지 않게 False로 넣는다. 줄(BLOCKS)은 그대로 낸다.
DRAW_FRAME = True


# --- 색 상자 시작: tests/test_camera_color.py가 이 구간만 떼어 PC에서 돌려 본다
COLORS = ("BLUE", "GREEN", "RED", "YELLOW")
# 벨트 색에서 본 색 방향(도). atan2(b, a). 0°는 +a(빨강), 90°는 +b(노랑). camera-ros.py의 기준 각에서 보라를 뺐다.
REF_DEG = {"BLUE": -96.0, "RED": 33.0, "YELLOW": 90.0, "GREEN": 142.0}


def _clip(v):
    v = int(round(v))
    return -128 if v < -128 else (127 if v > 127 else v)


def gates(a0, b0, gap, l_min):
    """벨트 색 (a0, b0)을 기준으로 색마다 LAB 상자 (Lmin, Lmax, Amin, Amax, Bmin, Bmax). 순서는 COLORS다.
    상자는 서로 조금 겹친다(청록은 파랑·초록, 주황은 빨강·노랑). 겹친 덩어리의 이름은 name_of가 각도로 정한다."""
    return [
        (l_min, 100, _clip(a0 - 45), _clip(a0 + 25), -128, _clip(b0 - gap)),        # 파랑: b가 벨트보다 푸르다
        (l_min, 100, -128, _clip(a0 - gap), _clip(b0 - 15), 127),                    # 초록: a가 벨트보다 초록
        (l_min, 100, _clip(a0 + gap), 127, _clip(b0 - 25), 127),                     # 빨강: a가 벨트보다 붉다
        (l_min, 100, _clip(a0 - 30), _clip(a0 + 30), _clip(b0 + gap), 127),          # 노랑: b가 벨트보다 노랗다
    ]


def _angle_dist(x, y):
    d = abs(x - y) % 360.0
    return d if d <= 180.0 else 360.0 - d


def name_of(code, a, b, a0, b0):
    """덩어리 이름. 상자 하나에만 걸렸으면 그 색, 여럿(합쳐진 덩어리)이면 벨트 색에서 본 각도가 가장 가까운 색."""
    hits = [c for i, c in enumerate(COLORS) if code & (1 << i)]
    if len(hits) == 1:
        return hits[0]
    ang = math.degrees(math.atan2(b - b0, a - a0))
    return min(hits or list(COLORS), key=lambda c: _angle_dist(ang, REF_DEG[c]))


def follow_cast(a0, b0, a, b, follow, limit):
    """새로 잰 벨트 색 (a, b)를 follow 비율만큼 따라간 값. 믿을 범위(limit) 밖이면 그대로 둔다."""
    if abs(a) > limit or abs(b) > limit:
        return a0, b0
    return a0 + (a - a0) * follow, b0 + (b - b0) * follow
# --- 색 상자 끝


def _len(line):
    x1, y1, x2, y2 = line
    return ((x2 - x1) ** 2 + (y2 - y1) ** 2) ** 0.5


# (이름, 값을 꺼내는 함수, 소수 자리). camera-obj.py와 같은 값·같은 글이다(part_shapes.py가 읽는다).
FEATURES = [
    ("px", lambda b: b.pixels(), 0),
    ("w", lambda b: b.w(), 0),
    ("h", lambda b: b.h(), 0),
    ("rot", lambda b: b.rotation_deg(), 0),
    ("el", lambda b: b.elongation(), 2),
    ("den", lambda b: b.density(), 2),
    ("sol", lambda b: b.solidity(), 2),
    ("conv", lambda b: b.convexity(), 2),
    ("rnd", lambda b: b.roundness(), 2),
    ("per", lambda b: b.perimeter(), 0),
    ("M", lambda b: _len(b.major_axis_line()), 0),
    ("m", lambda b: _len(b.minor_axis_line()), 0),
    # 둘레 사각형 왼쪽 위 꼭짓점. 라인이 부품이 영역에 다 들어왔는지 볼 때 쓴다(line_controller_node.py align_on: lead).
    ("bx", lambda b: b.x(), 0),
    ("by", lambda b: b.y(), 0),
]


def shape(b):
    out = []
    for item in list(FEATURES):
        name, get, digits = item
        try:
            value = get(b)
        except Exception:
            FEATURES.remove(item)
            continue
        out.append("%s=%d" % (name, round(value)) if digits == 0 else "%s=%.2f" % (name, value))
    return ";".join(out)


# --- 밝기 조절 시작: camera-obj.py의 Brightness와 같은 글이다(tests/test_camera_color.py가 둘이 같은지 본다)
class Brightness:
    """한 장의 밝기를 보고 게인(dB)을 정한다. 센서는 부르지 않고, 바꿀 게인만 돌려준다."""

    def __init__(self, gain, lo, hi, step, clip_l, dark_room, release_l, hold, settle):
        self.gain, self.lo, self.hi, self.step = gain, lo, hi, step
        self.clip_l, self.dark_room, self.release_l = clip_l, dark_room, release_l
        self.hold, self.settle = hold, settle
        self.raise_limit = hi
        self.want = 0
        self.streak = 0
        self.wait = 0
        self.why = ""

    def update(self, roi_top, bright_uq, dark_med, level):
        """roi_top 영역 밝은 쪽 L, bright_uq 덩어리들의 상위 사분위 L 가운데 가장 큰 값(없으면 None),
        dark_med 가장 큰 덩어리의 가운데 L(없으면 None), level 지금 기준 L. 바꿀 게인이나 None."""
        if self.wait > 0:
            self.wait -= 1
            return None
        clip = roi_top >= self.clip_l or (bright_uq is not None and bright_uq >= self.clip_l)
        dark = dark_med is not None and dark_med < level + self.dark_room
        if bright_uq is None or bright_uq < self.clip_l - self.release_l:
            self.raise_limit = self.hi
        want = -1 if clip else (1 if dark else 0)
        if want != self.want:
            self.want, self.streak = want, 0
        if want == 0:
            return None
        self.streak += 1
        if self.streak < self.hold:
            return None
        self.streak = 0
        if want < 0:
            self.raise_limit = self.gain
            nxt = max(self.lo, self.gain - self.step)
            self.why = "잘림"
        else:
            nxt = min(self.hi, self.gain + self.step)
            if nxt >= self.raise_limit:
                return None
            self.why = "어두움"
        if nxt == self.gain:
            return None
        self.gain = nxt
        self.wait = self.settle
        return nxt
# --- 밝기 조절 끝


def start_sensor():
    """센서를 켜고 노출·게인·채널을 잠근다. 처음과, 화면을 못 받아 다시 켤 때 쓴다."""
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QVGA)
    sensor.skip_frames(time=2000)
    # 게인 → 노출 → 게인 순서로 잠근다(2026-12-10 cam1). 처음 게인을 고정할 때 노출이 자동 값(7600 µs)으로
    # 돌아가고, 노출을 고정하면 게인이 0 dB로 돌아가서다. 그래서 노출 앞에서 자동 게인을 끄고, 노출 뒤에 값을 넣는다.
    sensor.set_auto_gain(False, gain_db=GAIN_DB)
    if RGB_GAIN_DB is None:
        # 켤 때 2초 동안 돈 자동 화이트밸런스 값 그대로 잠근다. 2026-12-14 새 cam1 보드(펌웨어 4.4.3)는 고정 채널 게인이
        # 실제로 먹어서 파랑이 절반으로 줄어 화면이 누렇고 빨강을 노랑으로 읽었다(예전 보드는 먹지 않아 이 동작과 같았다).
        sensor.set_auto_whitebal(False)
        try:
            # 자동 화이트밸런스는 색만이 아니라 밝기까지 낮춘다(새 cam1: R·G −6 dB, B −3 dB로 잠겨 화면 밝기가 반 아래).
            # 세 채널 비율(색)은 두고, 가장 낮은 채널이 0 dB가 되게 함께 올려 밝기를 되돌린다.
            g = sensor.get_rgb_gain_db()
            lift = -min(g)
            if lift > 0.1:
                sensor.set_auto_whitebal(False, rgb_gain_db=tuple(v + lift for v in g))
        except Exception:
            pass
    else:
        try:
            sensor.set_auto_whitebal(False, rgb_gain_db=RGB_GAIN_DB)
        except Exception:
            sensor.set_auto_whitebal(False)
            print("채널 게인을 쓰지 못함")
    try:
        print("화이트밸런스 채널 게인: %s dB" % (sensor.get_rgb_gain_db(),))
    except Exception:
        pass
    sensor.set_auto_exposure(False, exposure_us=EXPOSURE_US)
    sensor.set_auto_gain(False, gain_db=GAIN_DB)
    sensor.skip_frames(time=300)


def make_bright():
    # 적은 값이 아니라 실제 게인에서 시작한다. 처음 조절이 엉뚱한 값으로 튀지 않게.
    return Brightness(sensor.get_gain_db(), GAIN_MIN_DB, GAIN_MAX_DB, GAIN_STEP_DB, CLIP_L, DARK_ROOM, RELEASE_L,
                      GAIN_HOLD, GAIN_SETTLE)


start_sensor()

# 처음 벨트 색. 켤 때 부품이 영역에 있으면 그 색이 섞이니, 믿을 범위 밖이면 무채색(0, 0)에서 시작한다.
st = sensor.snapshot().get_statistics(roi=OBJ_ROI)
cast_a, cast_b = follow_cast(0.0, 0.0, st.a_median(), st.b_median(), 1.0, CAST_LIMIT)
thresholds = gates(cast_a, cast_b, CHROMA_GAP, L_MIN)
print("색 찾기: 노출 %d us, 게인 %.1f dB, 영역 %s, 벨트 색 a %.1f b %.1f, 상자 %s" % (
    sensor.get_exposure_us(), sensor.get_gain_db(), OBJ_ROI, cast_a, cast_b, thresholds))
bright = None
if AUTO_GAIN:
    bright = make_bright()
    print("밝기 조절 켬: 게인 %.1f dB (%.1f~%.1f), 노출 %d us 고정" % (bright.gain, GAIN_MIN_DB, GAIN_MAX_DB, EXPOSURE_US))

frame = 0
while True:
    try:
        img = sensor.snapshot()
    except RuntimeError as exc:
        # 가끔 센서가 화면을 3초 넘게 못 보낸다(Frame capture has timed out, 2026-12-10 cam1 셀에서 한 번).
        # 스크립트가 죽으면 BLOCKS가 끊겨 라인이 선다. 그 장은 넘기고 센서를 다시 켜 이어 돈다(약 2.5초).
        print("센서 다시 켬: %s" % exc)
        start_sensor()
        if bright is not None:
            bright = make_bright()
        continue
    hist = img.get_histogram(roi=OBJ_ROI)
    blobs = img.find_blobs(thresholds, roi=OBJ_ROI, pixels_threshold=MIN_PIXELS, area_threshold=MIN_PIXELS,
                           merge=True, margin=MERGE_MARGIN)
    blobs = sorted(blobs, key=lambda b: -b.pixels())
    found, names = [], []
    uq, med = None, None
    for i, b in enumerate(blobs):
        # 그리기 전에 잰다. 색 상자에 든 픽셀만 본다.
        bs = img.get_statistics(roi=b.rect(), thresholds=thresholds)
        name = name_of(b.code(), bs.a_mean(), bs.b_mean(), cast_a, cast_b)
        names.append(name)
        found.append("%s@%d,%d;%s" % (name, b.cx(), b.cy(), shape(b)))
        if i < 2:
            uq = bs.l_uq() if uq is None else max(uq, bs.l_uq())
            if i == 0:
                med = bs.l_median()
    frame += 1
    if not blobs and frame % CAST_EVERY == 0:
        st = img.get_statistics(roi=OBJ_ROI)
        na, nb = follow_cast(cast_a, cast_b, st.a_median(), st.b_median(), CAST_FOLLOW, CAST_LIMIT)
        new = gates(na, nb, CHROMA_GAP, L_MIN)
        cast_a, cast_b = na, nb
        if new != thresholds:
            thresholds = new
            print("벨트 색 a %.1f b %.1f, 상자 다시 정함" % (cast_a, cast_b))
    if bright is not None:
        g = bright.update(hist.get_percentile(ROI_CLIP_P).l_value(), uq, med, L_MIN)
        if g is not None:
            sensor.set_auto_gain(False, gain_db=g)
            print("밝기 게인 %.1f dB (%s)" % (g, bright.why))
    if DRAW_FRAME:
        for b, name in zip(blobs, names):
            color = DRAW.get(name, (255, 0, 255))
            img.draw_rectangle(b.rect(), color=color)
            img.draw_cross(b.cx(), b.cy(), color=color, size=6)
            img.draw_string(b.x(), max(b.y() - 10, 0), name, color=color)
        img.draw_rectangle(OBJ_ROI, color=OBJ_ROI_COLOR)
    print("BLOCKS " + " ".join(found) if found else "BLOCKS")
