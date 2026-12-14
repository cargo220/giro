# 벨트 위의 물건을 모양·색과 상관없이 찾는다. OpenMV 보드에서 돈다.
# camera-ros.py는 다섯 색 블럭만 이름을 붙여 잡는다. 흰 머플러 모형처럼 색이 옅거나 모양이 다른 물건은
# 그 판별에 걸리지 않는다. 이 파일은 "어두운 벨트보다 밝은 덩어리"를 물건으로 보고 그 가운데를 낸다.
#
# 줄 형식은 camera-ros.py와 같다: "BLOCKS OBJ@170,67". 물건이 없으면 "BLOCKS"이다.
# 그래서 block_bridge_node.py(-p script:=camera-obj.py), calib_arm.py(--detect obj)가 그대로 읽는다.
# 2026-12-10부터 가운데 뒤에 모양 값을 ;로 붙인다(부품 구별용, part_shapes.py가 읽는다). 예:
#   "BLOCKS OBJ@198,163;px=3920;w=112;h=49;rot=4;el=0.55;den=0.71;sol=0.88;conv=0.92;rnd=0.40;per=330;M=114;m=50;bx=142;by=139"
#   px 덩어리 픽셀 수, w h 둘레 사각형, rot 장축 각도(0~180°), el 길쭉함(0 둥글다 ~ 1 선), den 둘레 사각형 채움,
#   sol 볼록 껍질 채움(구멍·파인 곳이 있으면 작다), conv 볼록함, rnd 둥근 정도, per 둘레, M m 장축·단축 길이(px),
#   bx by 둘레 사각형 왼쪽 위 꼭짓점(라인이 부품이 영역에 다 들어왔는지 볼 때 쓴다).
# 펌웨어에 없는 값은 빼고 낸다. 가운데만 읽는 쪽(BLOCK_RE "이름@x,y")은 뒤의 ;값을 무시한다.
# 가운데는 덩어리 픽셀의 무게중심이다. 물건이 탐색 영역 밖으로 걸치면 잘린 만큼 가운데가 틀어진다.
#
# 2026-12-03 실습 셀 카메라 1에서 잰 값(노출 3000 µs, 게인 24 dB):
#   벨트 L 0~3, 흰 머플러 몸통 L 67~81, 롤러 틀 끝 L 58 안팎, 벨트 고정 브래킷 L 31~63(작은 덩어리)
#   그때는 노출 3000 µs, L 50 이상을 물건으로 봤다.
# 2026-12-10 같은 카메라, 그날 조명과 원기둥(M1)으로 다시 쟀다(게인 24 dB, 영역 아래 20% 지점을 벨트로 봄):
#   노출 3000 µs  벨트 L 2~6,   원기둥 몸통 평균 L 38  → L 50 이상은 반사 띠 약 700 px만 넘어 잡혔다 말았다 하고
#                                                       두 덩어리로 갈라졌다(현장에서 "블럭 2개"·인식 안 됨, 빛을 비추면 잡힘)
#   노출 5000 µs  벨트 L 16~18, 원기둥 몸통 평균 L 47~51, 최소 L 28~30
#   노출 8000 µs  벨트 L 26,    원기둥 몸통 평균 L 56   (12000 µs면 밝은 쪽 1%가 L 97로 날아가기 시작)
# 몸통과 벨트의 차이는 노출과 상관없이 L 30 안팎이다. 벨트 + 20이면 몸통만 한 덩어리(약 4200 px)로 5장 내내
# 같은 자리(1 px 안)에 잡혔다. 벨트 + 12~15는 원기둥 아래 조금 밝은 벨트까지 붙어 덩어리가 아래로 늘었다.
# 그래서 노출 5000 µs, 벨트 + 20(최소 L 25)으로 봤다. 조명을 바꾸면(검사용 위 조명을 달면) 다시 잰다.
# 같은 날 조금 뒤: 아래 롤러 바로 밑 벨트(영역 위 끝 y 121~132)가 롤러에 비친 빛으로 벨트 + 20 언저리라
# 따로 잡히거나 원기둥과 붙어(합치는 거리 6 px) "블럭 2개"·가운데 튐이 생겼다(카메라 화면으로 확인).
# 여유별로 8장씩 찍어 보니 +20은 늘 2개, +24부터 원기둥 하나(약 4350 px, 가운데 v 161~162), +28은 약 4050 px,
# +32는 약 3550 px였다. 양쪽에 여유를 두어 벨트 + 26으로 올렸다.

import sensor

# 물건을 찾는 영역 (x, y, w, h). 320×240 화면의 픽셀이다. 화면에 회색 틀로 그린다.
# 집을 물건을 찾는 구역이다. 화면 위쪽(y 30~96)에는 원기둥을 얹어 돌리는 흰 롤러 틀이 있다. 롤러는 놓는
# 자리라서 빼고, 그 아래 벨트만 본다(롤러 아래 끝에서 5 px 띄움). 롤러가 범위에 들어오면 빈 롤러도
# 밝은 덩어리라 물건으로 잡혔다(2026-12-03, 2026-12-10 두 번).
# 좌우는 머플러 양 끝(x 104~272)이 들어가게 블럭 범위(camera-ros.py SEARCH_ROI = 118, 66, 142, 136)보다
# 조금 넓혔다. 왼쪽 자(x 66 안쪽)는 뺐다. 카메라·벨트·롤러를 옮기면 다시 맞춘다.
# 아래 끝은 처음에 블럭 범위와 같은 y 203이었다. 원기둥(벨트 방향 약 47 px)이 다 들어가면서 벨트로 옮길 자리가
# 너무 좁아서(벨트로 보정할 때) 2026-12-10에 y 235까지 늘렸다. 늘린 띠(y 203~235)에서 따로 잡힌 덩어리는 없었다.
# 위 끝: 2026-12-10에 롤러 스테이션이 옮겨져 아래 롤러 밑단이 y 102~116에 걸쳐 들어왔다. 그 밑단이 두 번째
# 덩어리(약 500 px)로 잡혀 "블럭 2개"가 됐다(카메라 화면으로 확인). 그래서 위 끝을 밑단 아래 5 px인 y 121로 내렸다.
# 같은 날 더 내렸다: 롤러 바로 밑 벨트 띠(y 121~148)가 흰 롤러에 비친 빛으로 밝아서, 그 가까이 온 부품과 한 덩어리로
# 붙거나(기준이 낮을 때) 부품의 얇은 곳이 빠졌다(기준을 높였을 때). 띠를 아예 빼려고 위 끝을 y 152로 내렸다(Lee 결정).
# 영역 세로가 83 px(약 62 mm)라 패널은 긴 쪽을 벨트를 가로지르게 놓는다. 부품을 세우는 자리도 영역 가운데(v 193)다.
OBJ_ROI = (95, 152, 182, 83)
OBJ_ROI_COLOR = (128, 128, 128)

# 형광등은 전원 60 Hz라 1초에 120번 깜빡인다(주기 8.333 ms). 노출을 그 주기에 맞추면 장마다 밝기가 같다.
# 2026-12-10 5_rear 패널을 15장씩 찍어 견줬다(벨트 + 26 기준). 노출 5000 µs에서는 벨트가 L 12~14로 오르내리며
# 덩어리 픽셀이 ±14%, 볼록 껍질 채움(sol)이 ±22% 흔들렸다. 8333 µs에서는 픽셀 ±4%, sol ±2%, 채움 ±1%였다.
# 부품을 모양 값으로 구별하려면 흔들림이 작아야 해서 8333 µs로 바꿨다.
# 밝아진 만큼 롤러 밑 벨트 띠도 밝아져, 벨트 + 26에서는 롤러 가까이 둔 원기둥과 한 덩어리로 붙었다(위 끝 y 121,
# 가운데 v 154). 여유별로 8장씩: +26 붙음, +32 원기둥만(약 4400 px, 위 끝 y 136, v 156), +38 약 3690 px, +44 약 2540 px.
# 그래서 띠와 몇 L 떨어지게 벨트 + 34로 올렸다.
EXPOSURE_US = 8333
GAIN_DB = 0.0      # 실제로 쓰는 값. 이 노출에서 깜빡임 없이 가장 어둡다(노출 앞뒤로 넣는다)
RGB_GAIN_DB = (64.4, 60.0, 63.7)   # camera-capture.py와 같은 채널 게인. 흰색이 흰색으로 보인다

# 게인(2026-12-10 cam1 확인): 노출을 고정하면 게인이 0 dB로 돌아간다. 전에는 게인을 노출 앞에 넣어서, 위 기록의
# "게인 24 dB"는 적은 값일 뿐 실제로는 0 dB였다. 이제 게인 → 노출 → 게인 순서로 넣고 값도 0.0으로 적는다(동작은 같다).
# 수동 게인은 18.3 dB까지 들어가고, 채널 게인(RGB_GAIN_DB)은 이 펌웨어에서 먹히지 않는다.
# 8333 µs·0 dB가 깜빡임 없이 가장 어두운 설정이다. 링 반사는 이 설정에서 노랑·빨강에서 확인했고, 파랑·초록은 반사가 150~213이라 ring_unwrap.py의 고정 기준 200으로는 띠가 거의 안 잡힌다
# (docs/superpowers/specs/2026-12-10-camera-exposure-design.md '확인 결과').

# 밝기 조절(2026-12-10). 노출은 위 EXPOSURE_US(형광등 주기)에 묶어 두고, 밝기는 센서 게인으로만 맞춘다.
# 노출을 주기 사이 값으로 바꾸면 장마다 밝기가 다시 흔들린다. 게인은 깜빡임과 상관없다.
# 부품 색이 여럿이다. 노랑처럼 밝은 부품이 잘리면(덩어리 상위 사분위 L이나 영역 98% 지점 L이 CLIP_L 이상) 게인을
# 내리고, 어두운 부품이 기준에 겨우 걸리면(가장 큰 덩어리의 가운데 L이 기준 + DARK_ROOM 아래) 올린다.
# 잘려서 내린 게인 위로는 그 밝은 부품이 나갈 때까지(상위 사분위 L이 CLIP_L - RELEASE_L 아래) 올리지 않는다.
# camera-ros.py의 노출 조절(잘림이면 내리고 놓친 어두운 덩어리면 올림, 올림 제한)을 따랐고, 보라 전용 규칙은 뺐다.
# 끈다. 0 dB가 바닥이라 잘려도 더 내릴 수 없고, 게인을 바꾸면 모양 값(부품 지문)과 반사 검사 조건이 달라진다.
# 켜더라도 실제 게인에서 시작하고 0~18 dB 안에서만 움직인다. 켜고 끄기와 카메라마다 다른 값은 config/camera.json에서
# 바꾼다(camera_params.py가 올리기 전에 넣는다).
AUTO_GAIN = False
GAIN_MIN_DB = 0.0
GAIN_MAX_DB = 18.0  # 수동 게인 상한 18.3 dB(2026-12-10 실측)
GAIN_STEP_DB = 1.0
CLIP_L = 95
ROI_CLIP_P = 0.98
DARK_ROOM = 8
RELEASE_L = 10
GAIN_HOLD = 3      # 같은 판단이 이만큼 장 이어져야 바꾼다
GAIN_SETTLE = 4    # 바꾼 뒤 이만큼 장은 보지 않는다(센서에 반영되는 동안)

# 벨트 밝기 + L_MARGIN 이상을 물건으로 본다. 벨트가 아주 어두워져도 L_MIN 아래로는 내리지 않는다.
L_MIN = 25
L_MARGIN = 34
# 영역에서 이 비율 지점의 밝기를 벨트 밝기로 본다. 물건이 영역의 절반 넘게 덮어도 벨트를 잰다.
BELT_PERCENTILE = 0.2
# 이보다 작은 덩어리는 버린다(브래킷 끝, 반사 점). 머플러 몸통은 약 6700 px였다.
MIN_PIXELS = 150
# 이 거리(px) 안의 덩어리는 한 물건으로 합친다. 물건 하나가 그림자나 띠로 갈라져 보일 때가 있다.
MERGE_MARGIN = 6


DRAW = (255, 0, 255)


def _len(line):
    x1, y1, x2, y2 = line
    return ((x2 - x1) ** 2 + (y2 - y1) ** 2) ** 0.5


# (이름, 값을 꺼내는 함수, 소수 자리). 펌웨어가 모르는 값은 한 번 실패하면 다음부터 빼고 낸다.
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


# --- 밝기 조절 시작: tests/test_camera_params.py가 이 구간만 떼어 PC에서 돌려 본다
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
print("물건 찾기: 노출 %d us, 게인 %.1f dB, 영역 %s" % (sensor.get_exposure_us(), sensor.get_gain_db(), OBJ_ROI))
bright = None
if AUTO_GAIN:
    bright = make_bright()
    print("밝기 조절 켬: 게인 %.1f dB (%.1f~%.1f), 노출 %d us 고정" % (bright.gain, GAIN_MIN_DB, GAIN_MAX_DB, EXPOSURE_US))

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
    belt = hist.get_percentile(BELT_PERCENTILE).l_value()
    level = max(L_MIN, belt + L_MARGIN)
    blobs = []
    if level < 100:
        blobs = img.find_blobs([(level, 100, -128, 127, -128, 127)], roi=OBJ_ROI,
                               pixels_threshold=MIN_PIXELS, area_threshold=MIN_PIXELS,
                               merge=True, margin=MERGE_MARGIN)
    blobs = sorted(blobs, key=lambda b: -b.pixels())
    found = ["OBJ@%d,%d;%s" % (b.cx(), b.cy(), shape(b)) for b in blobs]
    if bright is not None:
        # 그리기 전에 잰다. 테두리를 먼저 그리면 그 선이 덩어리 밝기에 섞인다.
        uq, med = None, None
        for i, b in enumerate(blobs[:2]):
            st = img.get_statistics(roi=b.rect(), thresholds=[(level, 100, -128, 127, -128, 127)])
            uq = st.l_uq() if uq is None else max(uq, st.l_uq())
            if i == 0:
                med = st.l_median()
        g = bright.update(hist.get_percentile(ROI_CLIP_P).l_value(), uq, med, level)
        if g is not None:
            sensor.set_auto_gain(False, gain_db=g)
            print("밝기 게인 %.1f dB (%s)" % (g, bright.why))
    for b in blobs:
        img.draw_rectangle(b.rect(), color=DRAW)
        img.draw_cross(b.cx(), b.cy(), color=DRAW, size=6)
        img.draw_string(b.x(), max(b.y() - 10, 0), "OBJ %d,%d" % (b.cx(), b.cy()), color=DRAW)
    img.draw_rectangle(OBJ_ROI, color=OBJ_ROI_COLOR)
    print("BLOCKS " + " ".join(found) if found else "BLOCKS")
