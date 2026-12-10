# 카메라 노출 한 설정(8333 µs, 0 dB) 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 찾기 스크립트와 판정 프레임 수집이 노출 8333 µs·게인 0 dB를 실제로 쓰고, 그 값을 `config/camera.json` 한 곳에서 받게 한다.

**Architecture:** OpenMV 스크립트는 노출을 고정한 뒤 게인을 넣고 실제 게인을 읽어 줄로 남긴다. PC 쪽은 올리기 직전에 `camera_params`가 상수 줄을 바꿔 넣는다(이미 있는 구조). 수집 경로(`capture_dataset.py` → `camera-capture.py`)도 이 구조에 붙인다.

**Tech Stack:** OpenMV H7 fw 4.4.2(MicroPython), Python 3.10, unittest, OpenCV(검증용).

**Spec:** `docs/superpowers/specs/2026-12-10-camera-exposure-design.md`

## Global Constraints

- 노출 8333 µs(전원 60 Hz 형광등 한 주기), 게인 0 dB 고정. 8333 µs 아래로 내리지 않는다.
- 지금 셀의 실제 동작(8333 µs, 0 dB)이 바뀌면 안 된다(부품 지문·`L_MARGIN` 34 등이 어긋난다).
- `AUTO_GAIN`은 꺼 둔다(false). 켜도 화면이 날아가지 않게만 고친다: 실제 게인에서 시작, 범위 0~18 dB.
- `RGB_GAIN_DB`는 건드리지 않는다(먹히지 않지만 기록에 남는 값).
- 응답·주석·문서는 한국어. 커밋은 Lee가 말할 때만, 이 세션 파일만.
- 시험: `source /opt/ros/humble/setup.bash && python3 -m unittest discover -s tests -t .` (pytest는 이 PC에서 깨져 있다).

## Review Focus

1. 셀을 다시 켰을 때 cam1 결과가 바뀌는 것 — 고치기 전 값(노랑 px 2858±15, 영역 98% L97, 노랑 L 95/96)과 같아야 한다. Task 3 Step 1이 잰다.
2. `--exposure 7500`처럼 주기 배수가 아닌 노출 — 알리고 계속 찍어야 한다(멈추면 수집이 끊긴다). Task 2 `test_exposure_note`.
3. 카메라별로 게인을 0이 아닌 값으로 준 경우(`"cam2": {"GAIN_DB": 6.0}`) — 노출 뒤에 들어가야 한다. Task 1·2 `test_gain_after_exposure`.
4. `AUTO_GAIN`을 켠 채 노랑이 잘릴 때 — 0 dB에서는 더 내리지 않고(게인 줄 없음), 처음 조절이 18 dB로 튀지 않아야 한다. Task 1 `test_auto_gain_starts_from_actual_gain`.
5. 수집 중 노출을 번갈아 바꿀 때 게인이 풀리는 것 — 노출을 바꿀 때마다 게인을 다시 넣는다. Task 2 `test_gain_after_exposure`(번갈아 바꾸는 줄 뒤에도 게인 줄).

---

### Task 1: 찾기 스크립트 두 개(camera-obj.py, camera-color.py)

**Files:**
- Modify: `camera-obj.py:56`(GAIN_DB), `:66-75`(게인 범위), `:175-193`(센서 잠금·밝기 조절 생성)
- Modify: `camera-color.py:33`, `:49-58`, `:192-216` (같은 자리)
- Modify: `config/camera.json`(두 스크립트 `GAIN_DB` 0.0)
- Modify: `arm.md`(카메라 값과 밝기 조절 문단), 두 스크립트 머리 주석, `camera_params.py` 머리 주석
- Test: `tests/test_camera_color.py`, `tests/test_camera_params.py`

**Interfaces:**
- Produces: 두 스크립트의 켤 때 줄에 `게인 %.1f dB`(실제 값)가 들어간다. `Brightness` 클래스 글은 바꾸지 않는다(두 파일이 같은 글인지 보는 시험이 있다).

- [ ] **Step 1: 실패하는 시험 쓰기** (`tests/test_camera_color.py`)

```python
class GainOrderTest(unittest.TestCase):
    def test_gain_after_exposure(self):
        for path in (COLOR, OBJ):
            text = path.read_text(encoding="utf-8")
            exp = text.index("sensor.set_auto_exposure(False, exposure_us=EXPOSURE_US)")
            gain = text.index("sensor.set_auto_gain(False, gain_db=GAIN_DB)")
            self.assertGreater(gain, exp, path.name)
            self.assertRegex(text, r"(?m)^GAIN_DB = 0\.0")
            self.assertRegex(text, r"(?m)^GAIN_MIN_DB = 0\.0")
            self.assertRegex(text, r"(?m)^GAIN_MAX_DB = 18\.0")
```

가짜 sensor(`run_board`)를 고친다: 부른 순서를 `calls`에 남기고(`("exposure", us)`, `("gain", db)`), `get_gain_db()`는 마지막으로 넣은 게인을 돌려준다. 그 위에 시험 둘:

```python
    def test_runtime_order_and_start_line(self):        # BoardRunTest
        lines, _, calls = run_board(self.script(), [Frame(), Frame()])
        kinds = [c[0] for c in calls]
        self.assertLess(kinds.index("exposure"), kinds.index("gain"))
        self.assertTrue(any(ln.startswith("색 찾기:") and "게인 0.0 dB" in ln for ln in lines))

    def test_auto_gain_starts_from_actual_gain(self):   # 기존 test_auto_gain_lowers_on_clipped_yellow를 바꾼다
        clipped = Frame([Blob(0b1000)], blob_stats=Stats(90, 97, -8, 30), top=97)
        _, gains, _ = run_board(self.script(AUTO_GAIN=True), [Frame()] + [clipped] * 6)
        self.assertEqual(gains, [])                       # 0 dB 바닥에서는 더 내리지 않는다
        _, gains, _ = run_board(self.script(AUTO_GAIN=True, GAIN_DB=6.0), [Frame()] + [clipped] * 3)
        self.assertEqual(gains, [5.0])                    # 실제 게인(6)에서 한 칸
```

`run_board`는 `(lines, gains_after_setup, calls)`를 돌려준다. 기존 호출부는 셋째 값을 버리게 고친다.

- [ ] **Step 2: 시험이 실패하는지 확인**

Run: `python3 -m unittest tests.test_camera_color -v`
Expected: `test_gain_after_exposure`, `test_runtime_order_and_start_line`, `test_auto_gain_starts_from_actual_gain` FAIL(게인이 노출 앞, 24.0)

- [ ] **Step 3: 두 스크립트 고치기**

- 잠금 순서: `skip_frames(time=2000)` → 채널(`set_auto_whitebal`, 실패 처리 그대로) → `set_auto_exposure(False, exposure_us=EXPOSURE_US)` → `set_auto_gain(False, gain_db=GAIN_DB)` → `skip_frames(time=300)`. 노출 뒤 게인인 까닭(노출을 고정하면 게인이 0으로 돌아간다, 2026-12-10 cam1)을 한 줄 주석으로.
- `GAIN_DB = 0.0`, `GAIN_MIN_DB = 0.0`, `GAIN_MAX_DB = 18.0`(수동 상한 18.3 dB 실측).
- 켤 때 줄에 실제 게인: `camera-obj.py` `"물건 찾기: 노출 %d us, 게인 %.1f dB, 영역 %s"`, `camera-color.py` `"색 찾기: 노출 %d us, 게인 %.1f dB, 영역 %s, …"` — 값은 `sensor.get_gain_db()`.
- 밝기 조절 생성: `Brightness(sensor.get_gain_db(), GAIN_MIN_DB, …)`. 켬 줄의 게인도 실제 값.
- `config/camera.json`: `camera-obj.py`·`camera-color.py`의 `defaults.GAIN_DB`를 0.0으로, `note`에 "게인은 노출 뒤에 넣는다(실제 0 dB)".
- 머리 주석: `camera-color.py` 3행 "게인 24 dB에서 잰 값" → 실제 0 dB였음을 적는다. `camera-obj.py` 밝기 조절 설명의 범위. `camera_params.py` 정리 문단에 게인 사실 두 줄.
- `arm.md` 카메라 값 문단: 게인 사실(노출 뒤 게인, 실제 0 dB, 상한 18.3, 채널 게인 안 먹힘), 한 설정(8333 µs, 0 dB)으로 찾기·검사를 같이 한다는 것과 설계 문서 링크.

- [ ] **Step 4: 시험 통과 확인**

Run: `python3 -m unittest tests.test_camera_color tests.test_camera_params -v`
Expected: 모두 PASS(`test_brightness_is_same_as_camera_obj` 포함)

---

### Task 2: 판정 프레임 수집(camera-capture.py, capture_dataset.py)

**Files:**
- Modify: `camera_params.py`(새 함수 `exposure_note`, `values`가 그것을 쓴다)
- Modify: `camera-capture.py:22-44`, `:66-68`
- Modify: `capture_dataset.py:171-180`(`board_source`), `:599`(`--exposure` 기본값), `main`의 `board_source` 부르는 자리
- Modify: `config/camera.json`(`camera-capture.py` 항목), `dataset.md`(실물에서 먼저 확인할 것 → 노출)
- Test: `tests/test_capture_source.py`(새로)

**Interfaces:**
- Produces: `camera_params.exposure_note(us: int, mains_hz: float = 60) -> str | None` — 주기 정수배면 None, 아니면 `values()`가 쓰던 것과 같은 알림 글.
- Produces: `capture_dataset.board_source(exposures: list[int], camera: str | None = None) -> tuple[str, list[float]]` — 반환은 지금과 같다(주석 뺀 글, 채널 값).

- [ ] **Step 1: 실패하는 시험 쓰기** (`tests/test_capture_source.py`)

```python
class CaptureSourceTest(unittest.TestCase):
    def test_exposure_note(self):
        self.assertIsNone(cp.exposure_note(8333))
        self.assertIsNone(cp.exposure_note(16667))
        self.assertIn("정수배가 아니다", cp.exposure_note(7500))
        self.assertIn("정수배가 아니다", cp.exposure_note(4000))

    def test_board_source_uses_camera_values(self):
        text, rgb = capture_dataset.board_source([8333, 16667], "cam1")
        compile(text, "board", "exec")
        self.assertRegex(text, r"(?m)^EXPOSURES_US = \(8333, 16667,\)$")
        self.assertRegex(text, r"(?m)^GAIN_DB = 0\.0$")
        self.assertEqual(rgb, [64.4, 60.0, 63.7])

    def test_gain_after_exposure(self):
        text = (ROOT / "camera-capture.py").read_text(encoding="utf-8")
        first_exp = text.index("sensor.set_auto_exposure(False, exposure_us=EXPOSURES_US[index])")
        self.assertGreater(text.index("sensor.set_auto_gain(False, gain_db=GAIN_DB)"), first_exp)
        loop = text[text.index("while True:"):]
        switch = loop.index("sensor.set_auto_exposure(")
        self.assertIn("sensor.set_auto_gain(False, gain_db=GAIN_DB)", loop[switch:])   # 바꿀 때마다 다시

    def test_default_exposure(self):
        self.assertIn("default=[8333]", (ROOT / "capture_dataset.py").read_text(encoding="utf-8"))
```

- [ ] **Step 2: 시험이 실패하는지 확인**

Run: `python3 -m unittest tests.test_capture_source -v`
Expected: FAIL(`exposure_note` 없음, `board_source`가 camera를 받지 않음)

- [ ] **Step 3: 고치기**

- `camera_params.exposure_note`를 만들고 `values()`의 알림을 그것으로 바꾼다(글은 그대로).
- `camera-capture.py`: `EXPOSURES_US = (8333,)`, `GAIN_DB = 0.0`. 채널 → 첫 노출 → 게인 순서. 루프에서 노출을 바꾼 뒤 `set_auto_gain(False, gain_db=GAIN_DB)`를 다시 넣는다. 위 주석의 "camera-ros.py와 같은 값"을 "찾기 스크립트와 같은 값(config/camera.json)"으로.
- `config/camera.json`: `"camera-capture.py": {"defaults": {"GAIN_DB": 0.0}, "cam1": {}, "cam2": {}}`.
- `capture_dataset.board_source(exposures, camera=None)`: 글을 읽어 `camera_params.apply(text, camera_params.values(camera, BOARD_SCRIPT.name)[0])`를 먼저 하고, 그다음 지금처럼 `EXPOSURES_US` 줄을 바꾼다. `main`은 `board_source(args.exposure, args.camera)`로 부르고, 그 전에 노출마다 `exposure_note`가 있으면 찍는다(멈추지 않는다).
- `--exposure` 기본값 `[8333]`, 도움말에 "형광등 주기(8333)의 정수배".
- `dataset.md` "노출" 항목: 찾기와 같은 8333 µs·0 dB를 쓴다, min RGB로 링 띠를 본다, 설계 문서의 노출 표(4167/8333/16667)와 "16667에서 노란 몸체가 차 띠가 묻힌다", 예시 `--exposure 3000 7500`을 지운다.

- [ ] **Step 4: 시험 통과 확인**

Run: `source /opt/ros/humble/setup.bash && python3 -m unittest discover -s tests -t .`
Expected: 모두 OK(`test_capture_turn`의 `exposure=[7500]` 가짜 값은 그대로 둬도 통과)

---

### Task 3: 실물 확인 (cam1, 셀은 닫힌 상태, 링 조명 켬)

**Files:** 없음(스크래치 스크립트만). 결과는 설계 문서 끝 "확인 결과"에 적는다.

- [ ] **Step 1: 찾기 결과가 고치기 전과 같은지**

Run: `python3 camera_snap.py --camera cam1 --detect color --frames 10 --out <scratch>/after.png`
Expected: 카메라 줄 `게인 0.0 dB`, YELLOW 한 덩어리 10/10, px 2858±60 안, 영역 98% L 97±2. 다르면 멈추고 Lee에게 알린다(Review Focus 1).

- [ ] **Step 2: 원본 한 장에서 링 원 찾기**

스크래치 스크립트로 `capture_dataset.board_source([8333], "cam1")`를 올리고 `FrameParser`·`decode`로 한 장을 PNG로 남긴다(`rig.json`이 비어 있어 `capture_dataset.py` 본체는 쓰지 않는다). 그다음:
Run: `python3 ring_unwrap.py <scratch>/yellow-8333.png --debug <scratch>/circle.png`
Expected: 원을 찾는다(쓴 픽셀 20개 이상). 노랑 도장이 띠로 잡히면 `--center/--radius`를 준다(ring_unwrap 주석). 원 그림을 Lee에게 보인다.

- [ ] **Step 3: 빨강·파랑·초록**

Lee가 하나씩 올린다. 색마다 Step 1(`--label <색>`)과 Step 2를 되풀이한다. 색 이름이 맞는지, 덩어리 L 상위 사분위, 링 원을 표로 남긴다. 색 상자가 틀리면 `CHROMA_GAP`·상자 여유를 `camera_snap.py --set`으로 바꿔 보고, 맞춘 값을 `camera-color.py`에 넣고 `tests/test_camera_color.py`의 부품 색 시험 값을 실측으로 바꾼다.

- [ ] **Step 4: 전체 시험과 보고**

Run: `source /opt/ros/humble/setup.bash && python3 -m unittest discover -s tests -t .`
Expected: OK. 부모 세션(local_edc2d102…)에 "게인 실제 0 dB → 0.0으로 적음, 동작 같음, learn 다시 할 필요 없음(Step 1이 같을 때)"을 알린다.
