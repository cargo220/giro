# 벨트 위의 물건을 모양·색과 상관없이 찾는다. OpenMV 보드에서 돈다.
# camera-ros.py는 다섯 색 블럭만 이름을 붙여 잡는다. 흰 머플러 모형처럼 색이 옅거나 모양이 다른 물건은
# 그 판별에 걸리지 않는다. 이 파일은 "어두운 벨트보다 밝은 덩어리"를 물건으로 보고 그 가운데를 낸다.
#
# 줄 형식은 camera-ros.py와 같다: "BLOCKS OBJ@170,67". 물건이 없으면 "BLOCKS"이다.
# 그래서 block_bridge_node.py(-p script:=camera-obj.py), calib_arm.py(--detect obj)가 그대로 읽는다.
# 가운데는 덩어리 픽셀의 무게중심이다. 물건이 탐색 영역 밖으로 걸치면 잘린 만큼 가운데가 틀어진다.
#
# 2026-12-03 실습 셀 카메라 1에서 잰 값(노출 3000 µs, 게인 24 dB):
#   벨트 L 0~3, 흰 머플러 몸통 L 67~81, 롤러 틀 끝 L 58 안팎, 벨트 고정 브래킷 L 31~63(작은 덩어리)
# 그래서 노출을 3000 µs로 잠그고 L 50 이상을 물건으로 본다. 흰 물건이 날아가지 않는 노출이다.

import sensor

# 물건을 찾는 영역 (x, y, w, h). 320×240 화면의 픽셀이다. 화면에 회색 틀로 그린다.
# 집을 물건을 찾는 구역이다. 화면 위쪽(y 30~96)에는 원기둥을 얹어 돌리는 흰 롤러 틀이 있다. 롤러는 놓는
# 자리라서 빼고, 그 아래 벨트만 본다(롤러 아래 끝 y 96에서 5 px 띄움). 롤러가 범위에 들어오면 빈 롤러도
# 밝은 덩어리라 물건으로 잡혔다(2026-12-03).
# 좌우는 머플러 양 끝(x 104~272)이 들어가게 블럭 범위(camera-ros.py SEARCH_ROI = 118, 66, 142, 136)보다
# 조금 넓혔다. 왼쪽 자(x 66 안쪽)는 뺐다. 아래 끝은 블럭 범위와 같다. 카메라·벨트·롤러를 옮기면 다시 맞춘다.
OBJ_ROI = (95, 102, 182, 101)
OBJ_ROI_COLOR = (128, 128, 128)

EXPOSURE_US = 3000
GAIN_DB = 24.0
RGB_GAIN_DB = (64.4, 60.0, 63.7)   # camera-capture.py와 같은 채널 게인. 흰색이 흰색으로 보인다

# 이 밝기(L) 이상을 물건으로 본다. 벨트가 밝아지면(조명·노출 변화) 벨트 밝기 + L_MARGIN을 쓴다.
L_MIN = 50
L_MARGIN = 35
# 영역에서 이 비율 지점의 밝기를 벨트 밝기로 본다. 물건이 영역의 절반 넘게 덮어도 벨트를 잰다.
BELT_PERCENTILE = 0.2
# 이보다 작은 덩어리는 버린다(브래킷 끝, 반사 점). 머플러 몸통은 약 6700 px였다.
MIN_PIXELS = 150
# 이 거리(px) 안의 덩어리는 한 물건으로 합친다. 물건 하나가 그림자나 띠로 갈라져 보일 때가 있다.
MERGE_MARGIN = 6

DRAW = (255, 0, 255)

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.skip_frames(time=2000)
sensor.set_auto_gain(False, gain_db=GAIN_DB)
sensor.skip_frames(time=200)
try:
    sensor.set_auto_whitebal(False, rgb_gain_db=RGB_GAIN_DB)
except Exception:
    sensor.set_auto_whitebal(False)
    print("채널 게인을 쓰지 못함")
sensor.set_auto_exposure(False, exposure_us=EXPOSURE_US)
sensor.skip_frames(time=300)
print("물건 찾기: 노출 %d us, 영역 %s" % (sensor.get_exposure_us(), OBJ_ROI))

while True:
    img = sensor.snapshot()
    belt = img.get_histogram(roi=OBJ_ROI).get_percentile(BELT_PERCENTILE).l_value()
    level = max(L_MIN, belt + L_MARGIN)
    found = []
    if level < 100:
        blobs = img.find_blobs([(level, 100, -128, 127, -128, 127)], roi=OBJ_ROI,
                               pixels_threshold=MIN_PIXELS, area_threshold=MIN_PIXELS,
                               merge=True, margin=MERGE_MARGIN)
        for b in sorted(blobs, key=lambda b: -b.pixels()):
            found.append("OBJ@%d,%d" % (b.cx(), b.cy()))
            img.draw_rectangle(b.rect(), color=DRAW)
            img.draw_cross(b.cx(), b.cy(), color=DRAW, size=6)
            img.draw_string(b.x(), max(b.y() - 10, 0), "OBJ %d,%d" % (b.cx(), b.cy()), color=DRAW)
    img.draw_rectangle(OBJ_ROI, color=OBJ_ROI_COLOR)
    print("BLOCKS " + " ".join(found) if found else "BLOCKS")
