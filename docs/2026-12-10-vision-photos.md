# 부품 사진 모으기 순서표 (객체 인식용, 2026-12-10)

팔 좌표 작업이 끝난 뒤 한다. 셀(`cell.sh`)·라인·팔 도구·OpenMV IDE를 닫고 시작한다(카메라 포트 하나에 프로그램 하나). 설계는 `docs/superpowers/specs/2026-12-10-part-vision-design.md`.

**목표 시간**: 부품 하나에 1분 안쪽. 부품 15개면 cam1 약 25분, 패널 cam2 약 10분.

## 0. 준비 (카메라 없이, 3분)

1. **장비 기록 채우기**: `dataset/rig.json`(cam1)에서 비어 있는(null) 칸을 잰다. 비어 있으면 수집 도구가 멈춘다.
   - `camera_height_mm`: 벨트 윗면에서 카메라 렌즈 앞까지(mm)
   - `ring_height_mm`: 벨트 윗면에서 링 조명 아랫면까지(mm)
   - `ring_diameter_mm`: 링 조명 바깥지름(mm)
   - `ring_model`: 링 조명 이름(모르면 "모름"이라고 적는다)
   - cam2로도 찍으면 `dataset/rig-cam2.json`도 같은 칸을 채운다.
2. **링 조명을 켠다.** 노출은 도구가 8333 µs·0 dB로 잠근다. 바꾸지 않는다.
3. **부품 목록표를 채운다** (아래 표). 부품 ID는 영문·숫자·하이픈만, "종류-색", 불량품은 앞에 `NG-`를 붙인다.

| 부품 ID (예) | 모델 | 색 | 정상/불량 | 결함 (불량만) |
| --- | --- | --- | --- | --- |
| `M1-red` | M1 | red | 정상 | |
| `4tank-blue` | 4_tank | blue | 정상 | |
| `NG-4tank-yellow` | 4_tank | yellow | 불량 | dent 2.0 |
| `NG-5rear-red` | 5_rear | red | 불량 | warp 1.5 |
| … | | | | |

모델 이름: M1, M2, M3, 1_upper, 2_middle_L, 2_middle_R, 3_under_L, 3_under_R, 4_tank, 5_rear, 6_fender.

## 1. 종류 사진 (cam1, 화면 전달) — 부품마다 30초

`capture_stream.py`로 찍는다(2026-12-10 만듦, 가짜 보드로 시험함. 실물은 첫 부품에서 확인한다: 시작할 때 `카메라: 색 찾기: 노출 8300 us, 게인 -0.0 dB …` 줄이 떠야 한다). 저장은 `dataset/stream/<부품 ID>/`이고, 부품 기록(`dataset/parts/<부품 ID>.json`)에 모델·종류·색·불량 여부를 채워 두므로 2번에서는 광택만 묻는다.

```
python3 capture_stream.py --part 4tank-blue --model 4_tank --color blue --seconds 30
```

- 부품을 찾는 영역(롤러 밑 벨트) 안에 놓고 시작한다. 찍는 30초 동안:
  - 손으로 자리를 3~4번 옮긴다(앞뒤·좌우로 몇 cm). 손은 화면에서 빨리 빼고, 옮긴 뒤 1초 멈춘다.
  - 방향은 정해 둔 방향 그대로 둔다(작게 ±10°까지만 비튼다).
  - 원기둥도 벨트 위에서 같은 식으로 찍는다.
- 불량품도 똑같이 찍는다(`--part NG-4tank-yellow --model 4_tank --color yellow --ng`).
- 끝나면 저장 장 수와 "물건이 하나로 잡힌 장" 수가 뜬다. 100장 아래거나 하나로 잡힌 장이 60% 아래면 알려 준다. 같은 명령으로 다시 찍으면 번호가 이어진다.
- 모든 부품을 이 단계로 먼저 돌린다(보드 스크립트를 덜 바꾸려고).

## 2. 불량 판정 사진 (원본) — 부품마다 30초

지금 있는 수집 도구다. 처음 쓰는 부품 ID면 종류(flat/cowl/muffler)·색·광택을 물으니 앞글자만 친다.

**패널** (검사 자리에 세우고 20장):

```
python3 capture_dataset.py --part 4tank-blue --auto 0.5 --count 20
python3 capture_dataset.py --part NG-4tank-yellow --kind dent --depth 2.0 --width 10 --auto 0.5 --count 20
python3 capture_dataset.py --part NG-5rear-red --kind uneven --depth 1.5 --auto 0.5 --count 20
```

- 찍는 동안 부품을 1~2 mm씩 두세 번 옮긴다(결함이 링 띠의 여러 자리에 걸리게).
- 함몰은 폭을 넣어야 저장된다. 모르면 10으로 넣고 메모(`n`)에 "폭 추정"이라고 적는다. 휨(warp)은 `uneven`으로 넣는다.

**원기둥** (롤러에 얹고 한 바퀴, 24장):

```
python3 capture_dataset.py --part M1-red --turn 15
python3 capture_dataset.py --part NG-M1 --kind dent --depth 1.0 --width 8 --turn 15
```

- 컨트롤러가 Alarm·Hold면 열지 않는다. 팔 도구에서 먼저 푼다. 팔은 움직이지 않는다.

## 3. 패널 검사 자리가 cam2면 (Lee 답에 따라)

2번 패널 명령에 `--camera cam2`를 붙여 세로 벨트 검사 자리에서 같은 식으로 찍는다. cam2는 찾는 영역이 아직 cam1 값이라, 1번(종류 사진)은 cam2로 찍지 않는다.

## 4. 끝나고 확인 (1분)

```
ls dataset/frames | wc -l                      # 부품 수
du -sh dataset/                                # 크기
```

- 불량품 5개가 다 들어갔는지 목록표와 맞춘다.
- 현장 밖에서 이름표를 자동으로 만들고 학습한다. 다시 찍을 일이 없게, 빠진 부품이 없는지 여기서 본다.

## (선택) 팔 작업 중 토픽 녹화

셀이 돌 때 다른 터미널에서 녹화해 두면, 현장 밖에서 라인 연결을 다시 돌려 볼 수 있다. 화면 토픽은 1시간에 수 GB라 짧게(부품 몇 개 지나가는 동안) 한다. 디스크 남은 공간 약 48 GB(2026-12-10).

```
export ROS_DOMAIN_ID=27 ROS_LOCALHOST_ONLY=0
ros2 bag record -o bags/cell-$(date +%H%M) /camera/image_raw /blocks /line2/blocks
```
