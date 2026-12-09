# 셀 한 번에 띄우기 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 벨트·카메라·흡착컵 Mirobot 두 대를 `cell.sh` 하나로 띄우고, 팔을 ROS 토픽으로 움직인다(펌웨어 직선 이동).

**Architecture:** 컨트롤러마다 `cell_node.py`가 포트를 쥐고 벨트(D축)와 팔을 같이 맡는다. 시리얼·벨트·팔 작업 순서는 ROS 없이 시험할 수 있는 `cell_core.py`(실행)와 `cell_jobs.py`(작업 → 단계 목록)에 두고, 노드는 토픽만 잇는다. 조종·보정 도구는 `arm_ros.py`의 대리 객체로 같은 코드를 ROS 위에서 돌린다.

**Tech Stack:** Python 3.10, ROS 2 Humble(rclpy, launch, `std_msgs`만), pyserial, numpy, tmux, 시험은 표준 `unittest`(새 의존성 없음).

**Spec:** `docs/superpowers/specs/2026-12-03-cell-launch-design.md`

## Global Constraints

- 모든 글(주석, 로그, 문서, 커밋 메시지)은 한국어. 저장소의 기존 말투(평서 "-다")를 따른다.
- colcon 빌드 없이 `python3 파일`로 돈다. 새 메시지·서비스·액션 형식을 만들지 않는다. 팔 토픽은 `std_msgs/String`의 JSON이다.
- 새 pip/apt 의존성 없음. sudo가 필요한 일은 하지 않고 Lee에게 명령과 이유를 적어 부탁한다.
- 하드웨어: 실물 포트를 열거나 팔을 움직이는 시험은 Lee가 보는 앞에서, Lee 허락을 받고 한 단계씩만 한다. 다른 프로그램이 쓰는 포트는 열지 않는다. 자동 시험은 모두 가짜 시리얼로 한다.
- 일시 정지 풀기(`~`)와 원점 복귀(`$H`)는 사람이 `y`로 확인한 뒤에만 보낸다. 노드는 받은 대로 하되 Hold 중 `$H`는 보내지 않는다.
- 컨트롤러가 `SDing`으로 답하면 그 뒤로 `?` 말고 아무것도 보내지 않는다.
- 팔 이동은 직선 `G01`만 쓴다(`G00`, `G05` 안 씀).
- 브랜치는 `main`(Lee가 고름). 커밋은 Lee가 이 계획을 실행하라고 하면서 커밋도 맡겼을 때만 태스크마다 한다. 아니면 변경만 남기고 보고한다. `dataset/rig.json`, `captures/`, `.cursor/`, `.obsidian/`, 점이 0개인 `config/calib-*.json`은 커밋하지 않는다.
- 실행 전 확인: 다른 세션(보정 작업)이 같은 폴더에서 `arm_teleop.py`, `mirobot.py`, `launch/giro_line.launch.py`, `arm.md`, `calib_arm.py`, `arm_calib.py`, `camera-obj.py`를 고쳤다. 2026-12-03 기준으로 손은 뗐고 커밋은 아직이다. 이 계획도 그 파일들을 고치니, 그쪽 작업이 커밋된 것을 `git status`로 확인한 뒤 시작한다. 커밋 전이면 시작하지 말고 Lee에게 알린다. 그쪽이 더한 것은 지우지 않고 이어 쓴다: 관절 모드(`j` 키, `Arm.jog_joint`, `joint_feed_deg_min`), 보정 `n` 키, `calib_arm.py --detect obj`, 런치 `detect:=obj`(`camera-obj.py`), `arm_calib`의 닮음꼴 변환.
- 시험 명령(이 계획 전체): `bash -c "source /opt/ros/humble/setup.bash && cd /home/lee/giro && python3 -m unittest discover -s tests -t . -v"`. rclpy가 필요한 시험은 rclpy를 못 불러오면 건너뛴다.
- **팔·벨트 번갈이는 없다** (Lee 결정, 2026-12-09). 벨트 명령과 팔 명령은 들어오는 대로 컨트롤러에 보내고, 팔 작업 중에도 벨트 속도·이동·정지는 바로 적용한다. 그래서 단계가 끝났는지는 `Idle`이 아니라 **도착**으로 본다: 상태 줄의 좌표(관절 이동이면 관절 각도)가 목표와 0.5 mm(°) 안으로 두 번 연속 읽히면 도착. 보낸 뒤 0.4초가 지났는데 `Idle`이고 도착하지 않았으면 컨트롤러가 받지 않은 것이라 작업 실패(이유에 컨트롤러 오류 줄을 붙인다). 거리 ÷ 속도로 잡은 시간보다 5초 넘게 도착하지 않아도 실패.
- 고정 값: 상태 묻기 주기 0.05초(`conveyor.EXBOX_POLL`), 받지 않은 이동을 가리는 시간 0.4초, 불어서 놓기 0.5초, 벨트 한 칸 0.25초 분량, 벨트 최고 2400 mm/min, 벨트 거리 이동 900 mm/min. `/armN/state` 0.2초마다, `conveyor/position`·`conveyor/moving` 0.1초마다, `conveyor/state` 1초마다.
- 새 설정 칸 처음 값(`config/arms.json`, 팔 칸에 없으면 맨 위, 거기도 없으면 이 값): `approach_mm` 20.0, `slow_feed_mm_min` 600, `grip_wait_sec` 0.5. `safe_z_mm`, `z_min_mm`, `pick_z_mm`은 처음 값 없음(None).
- 벨트 잡기(다른 컨트롤러의 벨트 세우기) 값: 잡기 요청 0.5초마다, 1.5초 넘게 요청이 없으면 풀림, 2.0초 안에 못 세우면 작업 거절, D축 위치가 0.3초 동안 그대로면 선 것으로 본다. 토픽 `/cell/belt_hold`(요청)와 `/cell/belt_hold_state`(0.2초마다 상태), 둘 다 `std_msgs/String` JSON.
- 시연 흐름(스펙): arm2 혼자 cam1 구역에서 나눠, 원기둥은 벨트1 롤러(arm2 컨트롤러)에, 다각형은 arm1 컨트롤러의 벨트에 올린다. 컨트롤러 하나에 벨트 하나라 조종 도구의 벨트 키는 그 칸 팔의 컨트롤러로 간다(`belt_arm` 설정은 없앤다).

## Review Focus

1. **실행 중 USB가 빠진다** → 노드가 죽지 않고 팔 상태를 `Disconnected`로 내고, 벨트 `moving`은 false, 들어오는 작업은 거절한다. (태스크 3 시험 `test_serial_error_marks_disconnected`)
2. **컨트롤러가 `?`에 답하지 않는다(전원 꺼짐)** → 팔 작업은 "팔이 답하지 않는다"로 거절, 벨트 속도는 빈 답. (태스크 3 `test_no_status_rejects_job`)
3. **같은 명령이 빠르게 두 번 온다(키 반복, 두 번 누름)** → 두 번째는 거절되고 이동은 한 번만 나간다. (태스크 3 `test_second_job_rejected_while_busy`)
4. **흡착으로 부품을 든 채 노드를 다시 띄운다** → 뜨는 동안 `?` 말고 아무것도 보내지 않는다(흡착 끄기도 안 보냄). (태스크 3 `test_start_sends_only_status`)
5. **집어서 놓기 도중 런치나 한 라인을 Ctrl+C로 내린다** → 남은 단계는 보내지 않고 흡착은 그대로 둔다. 그 작업이 잡아 둔 다른 컨트롤러의 벨트는 1.5초 안에 저절로 풀려 원래 속도로 돈다. (태스크 3 `test_close_mid_job_sends_nothing_more`, `test_hold_lease_expires_and_resumes_previous_speed`)

---

## 파일 구조

| 파일 | 맡는 일 |
| --- | --- |
| `tests/__init__.py`, `tests/fake_mirobot.py` (새로) | 가짜 시계와 가짜 다기능 컨트롤러 시리얼. 모든 시험이 쓴다 |
| `mirobot.py` (고침) | `arm_setting()`, `arm_for_controller()`, `Arm.goto()` |
| `devices.py` (고침) | `line_for_controller()` |
| `conveyor.py` (고침) | 벨트 한 칸 계산을 `belt_chunk()`로 빼서 `ExboxConveyor`와 `cell_core`가 같이 쓴다 |
| `cell_jobs.py` (새로) | 팔 명령(JSON 사전) → 단계 목록, 높이·범위 검사. ROS·시리얼 없음 |
| `cell_core.py` (새로) | `CellController`: 시리얼을 쥔 스레드, 상태, 벨트, 단계 실행(도착 판정), 벨트 잡기, 멈춤 |
| `cell_node.py` (새로) | ROS 토픽 ↔ `CellController` |
| `arm_ros.py` (새로) | `RosLink`, `RosArm`(`mirobot.Arm`과 같은 메서드), `RosBlocks` |
| `arm_teleop.py`, `calib_arm.py` (고침) | `--ros`, 팔마다 높이 값, `Arm.goto()` 사용 |
| `arm_cmd.py` (새로) | 집어서 놓기·집는 높이 기록 명령줄 도구 |
| `launch/line_parts.py` (새로), `launch/giro_line.launch.py` (고침), `launch/giro_cell.launch.py` (새로) | 라인 하나의 노드 목록, 두 런치 |
| `cell_check.py`, `cell.sh` (새로) | 띄우기 전 점검, tmux 창 |
| `arm.md`, `README.md` (고침) | 사용법 |

---

### Task 1: 가짜 컨트롤러와 설정 도우미

**Files:**
- Create: `tests/__init__.py` (빈 파일), `tests/fake_mirobot.py`, `tests/test_settings.py`
- Modify: `mirobot.py`, `devices.py`, `conveyor.py:47,76`, `omv_legacy.py:33,55` (`exclusive=True`)

포트 잠금: 리눅스 시리얼은 두 프로그램이 같이 열 수 있어 2026-11-26에 읽기가 끊겼다. 우리 도구가 포트를 열 때마다 pyserial의 `exclusive=True`(flock 잠금)를 걸어, 우리 도구끼리는 두 번째가 열리지 않고 오류가 나게 한다. 오류 안내의 "busy" 검사(`mirobot.main`, `arm_teleop.main`, `conveyor_node.main` 등)는 "lock"도 같이 본다.

**Interfaces:**
- Produces:
  - `tests.fake_mirobot.FakeClock()`: `.now() -> float`, `.advance(sec)`. 호출 가능 객체로도 쓴다(`clock()` == `clock.now()`).
  - `tests.fake_mirobot.FakeSerial(clock, state="Idle")`: `.port`, `.write(bytes) -> int`, `.read(n) -> bytes`, `.close()`, `.reset_input_buffer()`; 시험용 `.log: list[str]`(CRLF 뺀 줄, 줄바꿈 없는 `~`도 `"~"`로), `.state`, `.pose: dict`, `.d: float`, `.pump: int`, `.joints: dict`(J1~J6), `.history: list[tuple[str, dict]]`(받은 명령과 그 순간의 pose 사본), `.silent: bool`(True면 `?`에 답 안 함), `.sding: bool`(True면 다음 이동 명령에 `SDing`으로 답하고 실행 안 함), `.reject_next: str | None`(문자열이면 다음 이동 명령에 그 줄, 예 `"Error,A102,Soft limit:X"`로 답하고 실행 안 함), `.fail: bool`(True면 read/write가 `serial.SerialException`).
    - 이동은 **받은 순서대로 한 줄씩** 실행한다(펌웨어가 차례로 실행한다는 가정). 줄마다 걸리는 시간이 지나야 그 줄의 결과(pose·d·joints)가 반영되고, 실행할 줄이 남아 있는 동안 상태는 `Run`.
    - `?` → `mirobot.STATUS_RE`가 읽는 상태 줄(`Angle(ABCDXYZ)`은 J4 J5 J6 D J1 J2 J3 순서). `M20 G90|G91 G01 X.. Y.. Z.. A.. B.. C.. F..` → pose, 0.2초. `M21 G91 G01 D.. F..` → `d`, `abs(D)/F*60`초. `M21 G91 G01 <X~C 가운데 하나><deg> F..` → 그 관절, 0.2초. `M3 S1000|S500|S0` → `pump` 1000/500/0, **줄을 기다리지 않고 바로**(흡착을 일찍 보내면 시험이 잡아내게). `$H` → 1초 동안 `Home`, 끝나면 `Idle`, pose를 원점(198.67, 0, 230.72, 0, 0, 0)으로. `~` → `Hold`면 `Idle`. `Hold`·`Alarm`일 때 이동은 기록만 하고 실행하지 않는다. 명령마다 `ok` 줄을 낸다.
  - `mirobot.arm_setting(cfg: dict, arm: str, key: str, default=None)`: `cfg["arms"][arm][key]` → `cfg[key]` → `default` 순서로 처음 None이 아닌 값.
  - `mirobot.arm_for_controller(cfg: dict, controller: str) -> str | None`: `controller`가 그 이름인 첫 팔.
  - `mirobot.Arm.goto(self, target: dict, safe_z: float, feed: int)`: `move_to` 세 번(지금 자리 Z를 `max(z, safe_z)`로 → 목표 위 `max(target z, safe_z)` → 목표). 지금 자리는 `self.status()["pose"]`.
  - `devices.line_for_controller(controller: str, cfg=None) -> tuple[str, dict] | tuple[None, None]`.

- [ ] **Step 1: 실패하는 시험 쓰기** (`tests/test_settings.py`)

```python
class SettingsTest(unittest.TestCase):
    def test_arm_value_wins_then_top_then_default(self):
        cfg = {"safe_z_mm": 150.0, "arms": {"arm1": {"safe_z_mm": 120.0}, "arm2": {}}}
        self.assertEqual(mb.arm_setting(cfg, "arm1", "safe_z_mm"), 120.0)
        self.assertEqual(mb.arm_setting(cfg, "arm2", "safe_z_mm"), 150.0)
        self.assertEqual(mb.arm_setting(cfg, "arm2", "approach_mm", 20.0), 20.0)
        self.assertIsNone(mb.arm_setting(cfg, "arm2", "z_min_mm"))

    def test_arm_for_controller(self):
        cfg = {"arms": {"arm1": {"controller": "ctrl1"}, "arm2": {"controller": "ctrl2"}}}
        self.assertEqual(mb.arm_for_controller(cfg, "ctrl2"), "arm2")
        self.assertIsNone(mb.arm_for_controller(cfg, "ctrl9"))

    def test_line_for_controller(self):
        cfg = {"lines": {"line1": {"controller": "ctrl1"}, "line2": {"controller": "ctrl2", "namespace": "line2"}}}
        self.assertEqual(devices.line_for_controller("ctrl2", cfg)[0], "line2")
        self.assertEqual(devices.line_for_controller("ctrl9", cfg), (None, None))

    def test_goto_sends_up_over_down(self):
        clock = FakeClock(); ser = FakeSerial(clock)
        arm = mb.Arm(mb.Controller(ser), "arm1", None)
        ser.pose.update(x=200.0, y=0.0, z=80.0)
        arm.goto({"x": 220.0, "y": 30.0, "z": 60.0, "a": 0.0, "b": 0.0, "c": 0.0}, 150.0, 2000)
        moves = [c for c in ser.log if c.startswith("M20 G90")]
        self.assertEqual(len(moves), 3)
        self.assertIn("Z150.00", moves[0]); self.assertIn("X220.00", moves[1]); self.assertIn("Z150.00", moves[1])
        self.assertIn("Z60.00", moves[2])

    def test_fake_serial_status_and_belt(self):
        clock = FakeClock(); ser = FakeSerial(clock)
        ser.write(b"M21 G91 G01 D-10.00 F900\r\n"); ser.write(b"M20 G91 G01 X5.00 Y0.00 Z0.00 A0 B0 C0.00 F2000\r\n")
        ser.write(b"?\r\n")
        status = mb.parse_status(ser.read(4096).decode().splitlines()[-1])
        self.assertEqual(status["state"], "Run"); self.assertAlmostEqual(status["d"], 0.0)   # 아직 첫 줄 실행 중
        clock.advance(0.7); ser.write(b"?\r\n")
        status = mb.parse_status(ser.read(4096).decode().splitlines()[-1])
        self.assertAlmostEqual(status["d"], -10.0); self.assertAlmostEqual(status["pose"]["x"], 198.67)  # 팔은 그 뒤
        clock.advance(0.3); ser.write(b"?\r\n")
        status = mb.parse_status(ser.read(4096).decode().splitlines()[-1])
        self.assertEqual(status["state"], "Idle"); self.assertAlmostEqual(status["pose"]["x"], 203.67)

    def test_second_open_of_same_port_fails(self):
        master, slave = os.openpty()
        path = os.ttyname(slave)
        first = mb.open_serial(path, 115200)
        with self.assertRaises(serial.SerialException):
            mb.open_serial(path, 115200)
        first.close(); os.close(master); os.close(slave)
```

- [ ] **Step 2: 시험이 실패하는지 본다** — 시험 명령 실행. 기대: `ModuleNotFoundError: tests.fake_mirobot` 또는 `AttributeError: arm_setting`.
- [ ] **Step 3: `tests/fake_mirobot.py`, `mirobot.arm_setting/arm_for_controller/Arm.goto`, `devices.line_for_controller` 구현, 포트 여는 네 곳과 `mirobot.open_serial`에 `exclusive=True`.** 가짜 시리얼은 스크래치패드의 `fakecell.FakeController`를 바탕으로 위 Interfaces의 명령을 더한다. `Arm.goto`의 상태 읽기가 실패하면(`None`) 아무것도 보내지 않고 `False`를 돌려준다(성공은 `True`).
- [ ] **Step 4: 시험 통과 확인** — 기대: `OK`.
- [ ] **Step 5: 커밋** (Global Constraints의 커밋 규칙대로) `git add tests mirobot.py devices.py` / 메시지 예: "가짜 다기능 컨트롤러와 팔마다 설정 값을 읽는 도우미를 더한다."

---

### Task 2: 팔 명령 → 단계 목록 (`cell_jobs.py`)

**Files:**
- Create: `cell_jobs.py`, `tests/test_cell_jobs.py`

**Interfaces:**
- Consumes: `mirobot.arm_setting`, `arm_calib.trusted`.
- Produces:
  - `class JobRejected(Exception)` — `str(exc)`가 사람이 읽을 거절 이유.
  - `settings(cfg: dict, arm: str) -> dict` — 키: `safe_z_mm`, `z_min_mm`, `feed_mm_min`, `approach_mm`, `slow_feed_mm_min`, `grip_wait_sec`, `pick_z_mm` (Global Constraints의 처음 값).
  - `plan_job(cmd: dict, status: dict | None, s: dict, poses: dict, calib: dict | None, own_line: str) -> list[tuple]` — `poses`는 그 팔의 저장한 자리(`{"이름": {"pose": {...}, "belt": "line2"(없어도 됨)}}`), `calib`는 그 팔·라인 카메라의 보정 파일 사전 또는 None, `own_line`은 이 컨트롤러의 라인 이름.
  - 단계 형식(태스크 3이 실행한다):
    - `("hold", line: str)` 다른 컨트롤러의 벨트 잡기. 작업이 건드리는 자리 가운데 `belt`가 `own_line`이 아닌 라인마다 하나씩, 단계 목록 맨 앞에 둔다. 자리의 `belt`는 저장한 자리의 `"belt"` 또는 명령의 pick·place 사전의 `"belt"`
    - `("move", pose: dict, feed: int)` 절대 직선 이동, pose는 x y z a b c 다 있음
    - `("jog", dx, dy, dz, dc, feed)` 상대 이동 (`Arm.jog`와 같은 명령)
    - `("jog_joint", joint: int, deg: float, feed: int)` 관절 하나 상대 회전 (보정 세션이 더한 `Arm.jog_joint`와 같은 `M21 G91 G01 <축><deg> F<feed>`). 명령은 `{"op": "jog_joint", "joint": 1~6, "deg"}`, feed는 그 팔의 `joint_feed_deg_min`(없으면 600). 관절 이동은 끝점 Z를 미리 알 수 없어 `z_min_mm` 검사를 하지 않는다(조종 도구의 관절 모드와 같다). 관절 번호가 1~6 밖이면 거절
    - `("pump", "on" | "off" | "blow")`
    - `("sleep", sec: float)`
    - `("home",)`, `("resume",)`
  - 명령 형식(`/armN/cmd`, 스펙의 칸): `{"id": str, "op": "jog", "dx", "dy", "dz", "dc"}`, `{"op": "move", "pose": {x,y,z[,a,b,c]}}` 또는 `{"op": "move", "name": str}`, `{"op": "pump", "mode": str}`, `{"op": "pick_place", "pick": {"x","y","z"} | {"name"}, "place": {"name"}}`, `{"op": "home"}`, `{"op": "resume"}`. `stop`은 태스크 3이 단계 없이 처리한다.

- [ ] **Step 1: 실패하는 시험 쓰기** (`tests/test_cell_jobs.py`)

```python
S = {"safe_z_mm": 150.0, "z_min_mm": 40.0, "feed_mm_min": 2000, "approach_mm": 20.0,
     "slow_feed_mm_min": 600, "grip_wait_sec": 0.5, "pick_z_mm": 55.0}
HERE = {"state": "Idle", "pose": {"x": 200.0, "y": 0.0, "z": 100.0, "a": 0.0, "b": 0.0, "c": 10.0}, "pump": 0}
POSES = {"rework": {"pose": {"x": 150.0, "y": 120.0, "z": 70.0, "a": 0.0, "b": 0.0, "c": 0.0}}}
CALIB = {"fit": {"range": {"x": [180.0, 280.0], "y": [-60.0, 60.0]}}}

class PlanJobTest(unittest.TestCase):
    def test_pick_place_sequence(self):
        steps = cj.plan_job({"op": "pick_place", "pick": {"x": 230.0, "y": 10.0, "z": 55.0},
                             "place": {"name": "rework"}}, HERE, S, POSES, CALIB, "line1")
        kinds = [st[0] for st in steps]
        self.assertEqual(kinds, ["move", "move", "move", "move", "pump", "sleep", "move",
                                 "move", "move", "move", "pump", "sleep", "pump", "move"])
        z = [st[1]["z"] for st in steps if st[0] == "move"]
        self.assertEqual(z, [150.0, 150.0, 75.0, 55.0, 150.0, 150.0, 90.0, 70.0, 150.0])
        self.assertEqual(steps[3][2], 600)                       # pick 높이로는 느리게
        self.assertEqual([st[1] for st in steps if st[0] == "pump"], ["on", "blow", "off"])
        self.assertEqual(steps[1][1]["c"], 10.0)                 # 좌표 pick은 지금 C를 유지, A B는 0

    def test_foreign_belt_spot_starts_with_hold(self):
        poses = dict(POSES, poly_drop={"pose": dict(POSES["rework"]["pose"], x=170.0), "belt": "line2"},
                     roller={"pose": dict(POSES["rework"]["pose"], x=160.0), "belt": "line1"})
        cmd = {"op": "pick_place", "pick": {"x": 230.0, "y": 10.0, "z": 55.0, "belt": "line1"}, "place": {"name": "poly_drop"}}
        steps = cj.plan_job(cmd, HERE, S, poses, CALIB, "line1")
        self.assertEqual(steps[0], ("hold", "line2"))
        self.assertEqual(sum(st[0] == "hold" for st in steps), 1)
        same = cj.plan_job(dict(cmd, place={"name": "roller"}), HERE, S, poses, CALIB, "line1")
        self.assertNotIn("hold", [st[0] for st in same])          # 자기 벨트는 잡지 않는다(펌웨어가 차례로 실행)

    def test_rejections(self):
        pick = {"op": "pick_place", "pick": {"x": 230.0, "y": 10.0, "z": 55.0}, "place": {"name": "rework"}}
        cases = [
            (pick, dict(S, z_min_mm=None), CALIB, "하한"),
            (pick, dict(S, safe_z_mm=None), CALIB, "안전 높이"),
            (pick, S, None, "보정"),
            (dict(pick, pick={"x": 400.0, "y": 10.0, "z": 55.0}), S, CALIB, "보정 범위"),
            (dict(pick, pick={"x": 230.0, "y": 10.0, "z": 30.0}), S, CALIB, "하한"),
            (dict(pick, place={"name": "없는자리"}), S, CALIB, "자리"),
            ({"op": "jog", "dz": -70.0}, S, CALIB, "하한"),
            ({"op": "fly"}, S, CALIB, "모르는"),
        ]
        for cmd, s, calib, word in cases:
            with self.assertRaises(cj.JobRejected) as ctx:
                cj.plan_job(cmd, HERE, s, POSES, calib, "line1")
            self.assertIn(word, str(ctx.exception))

    def test_jog_joint(self):
        steps = cj.plan_job({"op": "jog_joint", "joint": 2, "deg": -5.0}, HERE, S, POSES, None, "line1")
        self.assertEqual(steps, [("jog_joint", 2, -5.0, 600)])
        with self.assertRaises(cj.JobRejected):
            cj.plan_job({"op": "jog_joint", "joint": 7, "deg": 5.0}, HERE, S, POSES, None, "line1")

    def test_jog_allowed_without_z_min(self):
        steps = cj.plan_job({"op": "jog", "dz": -70.0}, HERE, dict(S, z_min_mm=None), POSES, None, "line1")
        self.assertEqual(steps, [("jog", 0.0, 0.0, -70.0, 0.0, 2000)])

    def test_move_by_name_goes_via_safe_z(self):
        steps = cj.plan_job({"op": "move", "name": "rework"}, HERE, S, POSES, None, "line1")
        self.assertEqual([st[1]["z"] for st in steps], [150.0, 150.0, 70.0])

    def test_state_gates(self):
        for state, op, word in [("Hold", "home", "Hold"), ("Idle", "resume", "Hold일 때만"),
                                ("Alarm", "move", "Alarm"), ("Hold", "jog", "Hold")]:
            with self.assertRaises(cj.JobRejected) as ctx:
                cj.plan_job({"op": op, "name": "rework"}, dict(HERE, state=state), S, POSES, None, "line1")
            self.assertIn(word, str(ctx.exception))
        self.assertEqual(cj.plan_job({"op": "home"}, dict(HERE, state="Alarm"), S, POSES, None, "line1"), [("home",)])
        with self.assertRaises(cj.JobRejected):
            cj.plan_job({"op": "move", "name": "rework"}, None, S, POSES, None, "line1")   # 답 없음
```

- [ ] **Step 2: 실패 확인** — 기대: `ModuleNotFoundError: cell_jobs`.
- [ ] **Step 3: `cell_jobs.settings()`, `cell_jobs.plan_job()` 구현.** 순서는 스펙의 "집어서 놓기"대로이고, place에도 pick과 같이 접근 높이 → 느리게 내린다. 모든 `move` 목표 Z가 `z_min_mm` 이상인지 본다. 이름으로 준 자리는 저장된 a b c를 쓴다. 상태 문구는 `arm_teleop.Teleop.ready()`의 말을 따른다(예: "Alarm이다. 팔 주변을 비우고 h → y로 원점 복귀부터 한다"). 답이 없으면 "팔이 답하지 않는다".
- [ ] **Step 4: 통과 확인** — 기대: `OK`.
- [ ] **Step 5: 커밋** — "팔 명령을 직선 이동 단계로 바꾸고 높이·보정 범위를 검사하는 cell_jobs를 더한다."

---

### Task 3: 컨트롤러 실행부 (`cell_core.py`)

**Files:**
- Create: `cell_core.py`, `tests/test_cell_core.py`
- Modify: `conveyor.py` (`belt_chunk()` 빼내기, `ExboxConveyor._step`이 그것을 부른다)

**Interfaces:**
- Consumes: `cell_jobs.plan_job/JobRejected/settings`, `mirobot.parse_status`, `conveyor` 상수, `tests.fake_mirobot`.
- Produces:
  - `conveyor.belt_chunk(value: int, state: str, position: float, target: float | None, direction: int) -> tuple[bytes | None, float | None, int]` — 보낼 명령(없으면 None), 새 target, 새 direction. 지금 `_step`의 계산 그대로.
  - `CellController(ser, line: str, arm: str | None, load_cfg, load_poses, load_calib, clock=time.time)` — `load_*`는 인자 없는 함수(작업마다 다시 읽는다). `arm`이 None이면 팔 명령은 모두 거절. `plan_job`에는 `own_line=line`을 넘긴다.
    - 벨트 잡기, 자기 벨트 쪽: `hold(holder: str)`(잡기 요청. 받을 때마다 1.5초 기한을 새로 연다), `release(holder: str)`, `hold_state() -> {"line", "held_by": list[str], "stopped": bool}`. 잡힌 동안: `value=0`, `speed`/`move`는 `"deferred"`로 마지막 것만 들고 있다가 모든 잡기가 풀리면 적용, `stop`은 바로. 잡히는 순간 돌던 속도는 들고 있는 값이 된다(자동 정렬 노드는 속도를 다시 보내지 않으니, 풀리면 원래대로 돌아야 한다). 그 사이 새 명령이 오면 그것으로 바뀐다. `stopped`는 `value == 0`, 보낼 벨트 이동 없음, D축 위치가 0.3초 동안 그대로일 때 True.
    - 벨트 잡기, 남의 벨트 쪽: 노드가 넣어 주는 두 함수 `request_hold(line, holder, on: bool)`와 `foreign_held(line, holder) -> bool`(기본값은 각각 아무것도 안 함, 늘 False). `("hold", line)` 단계는 `request_hold(line, arm, True)`를 부르고 `foreign_held`가 True가 되면 끝난다. 작업이 도는 동안 잡은 라인마다 0.5초마다 `request_hold(..., True)`를 다시 부른다. 2.0초 안에 True가 안 되면 작업 실패 "벨트 <line>을 세우지 못했다(그 라인의 노드가 떠 있는지 본다)". 작업이 끝나면(성공·실패·멈춤·`halted`·`close()`) 잡았던 라인마다 `request_hold(..., False)`.
    - `tick()` — 한 번: `?` 쓰기 → 읽기 → 상태·메시지 갱신 → 팔 단계 진행 → (작업 없을 때) 벨트 한 칸.
    - `start()` / `close()` — `tick()`을 0.05초마다 도는 스레드. `close()`는 스레드를 멈추고 포트를 닫는다. 벨트는 세우되(`value=0`) 흡착·팔에는 아무것도 보내지 않는다.
    - 벨트: `speed(v) -> str`, `stop() -> str`, `home() -> str`, `move(mm, feed=900) -> str`, `.position`, `.moving`, `.state`. 답은 `ExboxConveyor`와 같은 말(`"ok"`, `"alarm"`, `"hold"`, `"home"`, `""`)에 `"deferred"`(다른 팔이 이 벨트를 잡고 있어 풀린 뒤 적용)와 `"busy"`(팔 작업 중 `home`)를 더한다.
    - 팔: `submit(cmd: dict) -> str | None`(None이면 받음, 문자열이면 거절 이유. 거절도 `done`에 남긴다), `arm_state() -> dict`, `pop_done() -> list[dict]`.
    - `arm_state()` 칸: `arm`, `state`(상태 줄 그대로. 작업 중이면 `"Run"`, 포트 오류면 `"Disconnected"`, 답이 1초 넘게 없으면 `"NoReply"`), `pose`, `joints`, `d`, `pump`, `job`(`{"id","op","step","steps"}` 또는 None), `halted`, `log`(`[[번호, 줄], …]` 최근 20개, 번호는 계속 오른다).
    - `done` 사전: `{"id", "op", "ok": bool, "reason": str}`.
  - 단계 실행 규칙: `move`/`jog`/`jog_joint`는 보낼 때 목표(절대 좌표, 상대 이동이면 보낼 때의 좌표 + 이동량, 관절이면 관절 각도)를 정해 두고 **도착**(Global Constraints)하면 끝. 0.4초 뒤 `Idle`인데 도착하지 않았으면 실패 "목표에 닿지 않았다: <컨트롤러 오류 줄>", 예상 시간 + 5초가 지나도 실패 "시간 안에 닿지 않았다". `home`은 보낸 뒤 상태를 `"Home"`으로 두고 실제 상태 줄이 `Idle`일 때 끝. `pump`는 앞 단계가 끝났으니 바로 보내고 끝. `sleep`은 시계로. `resume`은 `~`(줄바꿈 없이)를 보내고 상태가 `Hold`가 아니게 되면 끝, 1.5초 넘게 `Hold`면 실패 "풀리지 않았다".
  - 번갈이 없음: 작업은 벨트가 돌고 있어도 받는다. 작업 중 `speed`/`move`/`stop`도 바로 적용한다(잡힌 벨트만 예외).
  - `{"op": "stop"}`: 남은 단계를 버리고 그 작업은 `ok False, reason "멈춤"`, stop 자신은 `ok True`.
  - `SDing` 줄이 오면 `halted=True`, 진행 중 작업은 실패 처리, 그 뒤로 `?` 말고 쓰지 않는다.

- [ ] **Step 1: 실패하는 시험 쓰기** (`tests/test_cell_core.py`). 도우미 `run(ctrl, clock, sec)`는 0.05초씩 시계를 밀며 `tick()`을 부른다.

```python
class CellCoreTest(unittest.TestCase):
    # setUp: clock=FakeClock(); ser=FakeSerial(clock); cfg는 Task 2의 S 값들을 arm1 칸에 둔 사전
    # ctrl = CellController(ser, "line1", "arm1", lambda: cfg, lambda: POSES, lambda: CALIB, clock=clock)
    # ctrl.load_poses처럼 load_* 함수는 속성으로 바꿔 끼울 수 있다

    def test_start_sends_only_status(self):
        ser.pump = 1000
        run(ctrl, clock, 1.0)
        self.assertEqual(set(ser.log), {"?"})

    def test_pick_place_runs_steps_in_order(self):
        run(ctrl, clock, 0.2)
        self.assertIsNone(ctrl.submit({"id": "a", "op": "pick_place", "pick": {"x": 230.0, "y": 10.0, "z": 55.0},
                                       "place": {"name": "rework"}}))
        run(ctrl, clock, 15.0)
        sent = [c for c in ser.log if c != "?"]
        self.assertEqual(sum(c.startswith("M20 G90") for c in sent), 9)
        i = next(i for i, c in enumerate(sent) if "Z55.00" in c)
        self.assertEqual(sent[i + 1], "M3 S1000")                # pick 높이에 닿은 바로 다음이 흡착
        self.assertEqual(ctrl.pop_done(), [{"id": "a", "op": "pick_place", "ok": True, "reason": ""}])
        self.assertEqual(ser.pump, 0)

    def test_pump_waits_for_arrival_while_belt_runs(self):
        run(ctrl, clock, 0.2); ctrl.speed(40); run(ctrl, clock, 0.5)       # 벨트가 도는 중
        self.assertIsNone(ctrl.submit({"id": "p", "op": "pick_place", "pick": {"x": 230.0, "y": 10.0, "z": 55.0},
                                       "place": {"name": "rework"}}))      # 벨트가 돌아도 받는다
        run(ctrl, clock, 20.0)
        pose_at_pump = next(p for c, p in ser.history if c == "M3 S1000")
        self.assertAlmostEqual(pose_at_pump["z"], 55.0, places=1)         # pick 높이에 도착한 뒤에만 흡착
        self.assertTrue(ctrl.pop_done()[0]["ok"])
        self.assertTrue(any(c.startswith("M21 G91 G01 D") for c, _ in ser.history[-20:]))  # 벨트는 계속 돈다

    def test_second_job_rejected_while_busy(self):
        run(ctrl, clock, 0.2)
        self.assertIsNone(ctrl.submit({"id": "1", "op": "jog", "dx": 5.0}))
        self.assertIn("작업 중", ctrl.submit({"id": "2", "op": "jog", "dx": 5.0}))
        run(ctrl, clock, 2.0)
        self.assertEqual(sum(c.startswith("M20 G91") for c in ser.log), 1)

    def test_belt_commands_apply_during_job(self):
        run(ctrl, clock, 0.2)
        ctrl.submit({"id": "1", "op": "move", "name": "rework"}); run(ctrl, clock, 0.1)
        self.assertEqual(ctrl.move(-30.0), "ok")                 # 작업 중에도 바로
        run(ctrl, clock, 0.2)
        self.assertIn("M21 G91 G01 D-30.00 F900", ser.log)
        self.assertEqual(ctrl.stop(), "ok")

    def test_rejected_move_fails_job_with_controller_line(self):
        run(ctrl, clock, 0.2); ser.reject_next = "Error,A102,Soft limit:X"
        ctrl.submit({"id": "r", "op": "jog", "dx": 300.0}); run(ctrl, clock, 1.0)
        done = ctrl.pop_done()[0]
        self.assertFalse(done["ok"]); self.assertIn("Soft limit", done["reason"])

    def test_sding_halts(self):
        run(ctrl, clock, 0.2); ser.sding = True
        ctrl.submit({"id": "1", "op": "jog", "dx": 5.0}); run(ctrl, clock, 1.0)
        n = len(ser.log); ctrl.speed(40); run(ctrl, clock, 1.0)
        self.assertEqual(set(ser.log[n:]), {"?"})
        self.assertTrue(ctrl.arm_state()["halted"])
        self.assertFalse(ctrl.pop_done()[0]["ok"])

    def test_hold_blocks_home_and_resume_releases(self):
        ser.state = "Hold"; run(ctrl, clock, 0.2)
        self.assertIn("Hold", ctrl.submit({"id": "1", "op": "home"}))
        self.assertIsNone(ctrl.submit({"id": "2", "op": "resume"})); run(ctrl, clock, 1.0)
        self.assertIn("~", ser.log); self.assertEqual(ctrl.arm_state()["state"], "Idle")

    def test_stop_drops_remaining_steps(self):
        run(ctrl, clock, 0.2)
        ctrl.submit({"id": "1", "op": "move", "name": "rework"}); run(ctrl, clock, 0.1)
        ctrl.submit({"id": "s", "op": "stop"}); run(ctrl, clock, 3.0)
        self.assertEqual(sum(c.startswith("M20 G90") for c in ser.log), 1)
        done = {d["id"]: d for d in ctrl.pop_done()}
        self.assertEqual((done["1"]["ok"], done["1"]["reason"]), (False, "멈춤")); self.assertTrue(done["s"]["ok"])

    def test_no_status_rejects_job(self):
        ser.silent = True; run(ctrl, clock, 1.5)
        self.assertEqual(ctrl.arm_state()["state"], "NoReply")
        self.assertIn("답하지 않는다", ctrl.submit({"id": "1", "op": "jog", "dx": 5.0}))
        self.assertEqual(ctrl.speed(40), "")

    def test_serial_error_marks_disconnected(self):
        run(ctrl, clock, 0.2); ser.fail = True; run(ctrl, clock, 0.2)
        self.assertEqual(ctrl.arm_state()["state"], "Disconnected"); self.assertFalse(ctrl.moving)
        self.assertIn("포트", ctrl.submit({"id": "1", "op": "jog", "dx": 5.0}))

    def test_close_mid_job_sends_nothing_more(self):
        run(ctrl, clock, 0.2)
        ctrl.submit({"id": "a", "op": "pick_place", "pick": {"x": 230.0, "y": 10.0, "z": 55.0}, "place": {"name": "rework"}})
        run(ctrl, clock, 0.3); ctrl.close(); n = len(ser.log)
        run(ctrl, clock, 2.0)                                    # 닫힌 뒤 tick()은 아무것도 하지 않는다
        self.assertEqual(len(ser.log), n); self.assertNotIn("M3 S0", ser.log)

    def test_own_belt_hold_defers_and_reports_stopped(self):
        run(ctrl, clock, 0.2); ctrl.speed(40); run(ctrl, clock, 0.5)
        ctrl.hold("arm2")
        self.assertEqual(ctrl.speed(60), "deferred")
        self.assertFalse(ctrl.hold_state()["stopped"])           # 아직 0.3초 안 지남
        for _ in range(20):
            ctrl.hold("arm2"); run(ctrl, clock, 0.1)
        self.assertEqual(ctrl.hold_state(), {"line": "line1", "held_by": ["arm2"], "stopped": True})
        n = sum(c.startswith("M21") for c in ser.log)
        ctrl.release("arm2"); run(ctrl, clock, 0.5)
        self.assertGreater(sum(c.startswith("M21") for c in ser.log), n)   # 들고 있던 속도 60이 적용됐다

    def test_hold_lease_expires_and_resumes_previous_speed(self):
        run(ctrl, clock, 0.2); ctrl.speed(40); run(ctrl, clock, 0.5)
        ctrl.hold("arm2"); run(ctrl, clock, 1.6)
        self.assertEqual(ctrl.hold_state()["held_by"], [])
        n = sum(c.startswith("M21") for c in ser.log); run(ctrl, clock, 0.5)
        self.assertGreater(sum(c.startswith("M21") for c in ser.log), n)   # 잡히기 전 속도 40으로 다시 돈다

    def test_hold_step_waits_then_times_out(self):
        calls = []
        ctrl.request_hold = lambda line, holder, on: calls.append((line, holder, on))
        ctrl.foreign_held = lambda line, holder: False
        poses = dict(POSES, poly_drop={"pose": POSES["rework"]["pose"], "belt": "line2"})
        ctrl.load_poses = lambda: poses
        run(ctrl, clock, 0.2)
        ctrl.submit({"id": "h", "op": "move", "name": "poly_drop"}); run(ctrl, clock, 2.5)
        self.assertFalse(any(c.startswith("M20") for c in ser.log))          # 벨트가 안 서서 움직이지 않았다
        self.assertIn("세우지 못했다", ctrl.pop_done()[0]["reason"])
        self.assertGreaterEqual(sum(1 for c in calls if c[2]), 4)             # 0.5초마다 다시 요청
        self.assertEqual(calls[-1], ("line2", "arm1", False))                # 끝나면 놓는다

    def test_hold_step_proceeds_when_granted(self):
        ctrl.request_hold = lambda line, holder, on: None
        ctrl.foreign_held = lambda line, holder: True
        ctrl.load_poses = lambda: dict(POSES, poly_drop={"pose": POSES["rework"]["pose"], "belt": "line2"})
        run(ctrl, clock, 0.2)
        ctrl.submit({"id": "h", "op": "move", "name": "poly_drop"}); run(ctrl, clock, 3.0)
        self.assertTrue(ctrl.pop_done()[0]["ok"])

    def test_belt_chunk_matches_old_step(self):
        cmd, target, direction = conveyor.belt_chunk(40, "Idle", 0.0, None, 0)
        self.assertEqual(cmd, b"M21 G91 G01 D4.00 F960\r\n"); self.assertEqual((target, direction), (4.0, 1))
```


- [ ] **Step 2: 실패 확인** — 기대: `ModuleNotFoundError: cell_core`.
- [ ] **Step 3: `conveyor.belt_chunk()`를 빼고 `ExboxConveyor._step`이 부르게 고친 뒤, `cell_core.CellController` 구현.** 시리얼은 `tick()` 안에서만 만진다(`submit`/`speed` 등은 잠금 아래 요청만 남긴다). `tick()`에서 `serial.SerialException`이 나면 `Disconnected`로 두고 스레드를 끝낸다. `close()`는 스레드를 멈춘 뒤 포트를 닫는다(스레드가 없으면 바로 닫는다).
- [ ] **Step 4: 통과 확인** — Task 1~3 시험 모두 `OK`. `python3 conveyor.py --help`가 그대로 뜨는지도 본다.
- [ ] **Step 5: 커밋** — "포트 하나에서 벨트와 팔 작업을 같이 돌리고, 팔 단계는 목표 도착으로 넘기는 CellController를 더한다."

---

### Task 4: ROS 노드 (`cell_node.py`)

**Files:**
- Create: `cell_node.py`, `tests/test_cell_node.py`

**Interfaces:**
- Consumes: `CellController`, `cell_jobs.settings`, `arm_calib.load/calib_path`, `devices`, `mirobot.load_config/open_serial`, `arm_teleop.load_poses`.
- Produces:
  - `CellNode(controller: CellController, arm: str | None, pause_sec: float = 0.0)` — rclpy `Node` 이름 `"cell"`. 토픽은 스펙과 같다:
    - 상대 이름(라인 namespace 아래): 구독 `conveyor/speed` Int32, `conveyor/stop` Empty, `conveyor/home` Empty, `conveyor/move` Float32, `blocks` String; 발행 `conveyor/state` Int32, `conveyor/position` Float32, `conveyor/moving` Bool. 동작과 로그 문구는 `conveyor_node.py`와 같고, `"deferred"`는 "다른 팔이 이 벨트를 잡고 있어 풀린 뒤 적용한다", `"busy"`는 "팔 작업 중에는 원점 복귀를 보내지 않는다".
    - 절대 이름(`arm`이 있을 때): 발행 `/<arm>/state` String(JSON, `arm_state()`), `/<arm>/done` String(JSON); 구독 `/<arm>/cmd` String(JSON). JSON이 깨졌거나 `id`·`op`가 없으면 `done`에 `ok False, reason "명령 형식"`.
    - 벨트 잡기(모든 컨트롤러 노드가 같이 쓰는 절대 이름): 구독·발행 `/cell/belt_hold` String `{"line", "holder", "on": bool}` — 자기 `line`이면 `controller.hold/release`, `controller.request_hold`는 이 토픽으로 발행. 발행 `/cell/belt_hold_state` String(`hold_state()`) 0.2초마다; 구독해서 라인마다 마지막 상태와 받은 시각을 둔다. `controller.foreign_held(line, holder)`는 그 라인 상태가 0.5초 안에 왔고, `holder`가 `held_by`에 있고, `stopped`일 때 True.
  - 실행: `python3 cell_node.py --ros-args -p controller:=ctrl2 -p line:=line1 [-p arm:=arm2] [-p pause_sec:=0.0]`. `line`을 비우면 `devices.line_for_controller(controller)`로 정한다. `arm`을 비우면 `arms.json`에서 그 컨트롤러의 팔을 찾고(`arm_for_controller`), `arm:=none`이면 팔 없이 벨트만. `load_calib`은 `devices.line_for_controller(controller)`의 카메라로 `calib-<arm>-<camera>.json`을 읽는다.
  - 뜰 때 로그 한 줄: "컨트롤러 ctrl1 <포트> 벨트 + 팔 arm1".

- [ ] **Step 1: 실패하는 시험 쓰기** (`tests/test_cell_node.py`, rclpy 없으면 `skipTest`). 가짜 시리얼의 `CellController`(실제 스레드, 실제 시계)로 `CellNode`를 만들고, 시험용 노드 하나로 주고받는다. `SingleThreadedExecutor`에 둘 다 넣고 최대 5초 돌린다.

```python
    def test_cmd_done_and_state_round_trip(self):
        pub("/arm1/cmd", '{"id": "j1", "op": "jog", "dx": 5.0}')
        done = wait_for("/arm1/done", lambda d: d["id"] == "j1")
        self.assertTrue(done["ok"])
        state = wait_for("/arm1/state", lambda s: s["job"] is None)
        self.assertAlmostEqual(state["pose"]["x"], 198.67 + 5.0, places=1)

    def test_bad_json_reports_format(self):
        pub("/arm1/cmd", "not json")
        self.assertEqual(wait_for("/arm1/done", lambda d: True)["reason"], "명령 형식")

    def test_belt_topics_unchanged(self):
        pub_float("conveyor/move", -10.0)
        self.assertTrue(wait_for_bool("conveyor/moving", True))
        self.assertAlmostEqual(wait_for_float("conveyor/position", lambda p: abs(p + 10.0) < 0.1), -10.0, places=1)

    def test_place_on_other_controllers_belt_stops_it_first(self):
        # 두 번째 CellNode: namespace "line2", 팔 없음, 자기 가짜 시리얼 ser2. 첫 노드의 arm1 자리 poly_drop에 "belt": "line2"
        pub_int("/line2/conveyor/speed", 40); wait(lambda: ser2.d > 2.0)
        pub("/arm1/cmd", '{"id": "p", "op": "move", "name": "poly_drop"}')
        first_move_at = wait(lambda: first_index(ser1.log, "M20 G90"))
        d_at_move = ser2_d_when(first_move_at)                    # 첫 팔 이동을 보낸 순간의 벨트2 D
        self.assertAlmostEqual(ser2_d_now_after(0.5), d_at_move, places=2)  # 그 뒤로 벨트2는 그대로
        self.assertTrue(wait_for("/arm1/done", lambda d: d["id"] == "p")["ok"])
        d_done = ser2.d; time.sleep(1.0)
        self.assertGreater(ser2.d, d_done)                        # 작업이 끝나자 들고 있던 속도로 다시 돈다
```

`ser2_d_when`·`ser2_d_now_after`는 가짜 시리얼 `ser2`에 매 `?`마다 (시각, d)를 남기게 해 두고 그 기록에서 읽는 시험 도우미다.

- [ ] **Step 2: 실패 확인** — 기대: `ModuleNotFoundError: cell_node` (ROS 환경을 불러온 셸에서).
- [ ] **Step 3: `cell_node.py` 구현.** `conveyor_node.py`의 구조(시그널 처리, `ExternalShutdownException`, 끝날 때 `shutdown()`)를 따른다. 포트 열기 실패는 "컨트롤러 포트를 열지 못했다: …"를 찍고 1로 끝낸다. 0.1초 타이머로 `pop_done()`을 발행한다.
- [ ] **Step 4: 통과 확인** — 기대: `OK`.
- [ ] **Step 5: 커밋** — "컨트롤러 노드가 벨트 토픽은 그대로 받고 팔을 /armN/cmd로 움직이게 한다."

---

### Task 5: 런치 (`launch/line_parts.py`, `giro_line.launch.py`, `giro_cell.launch.py`)

**Files:**
- Create: `launch/line_parts.py`, `launch/giro_cell.launch.py`, `tests/test_line_parts.py`
- Modify: `launch/giro_line.launch.py` (라인 노드 만드는 부분을 `line_parts`로 옮긴다)

**Interfaces:**
- Consumes: `devices.line`, `mirobot.arm_for_controller`, `mirobot.load_config`.
- Produces:
  - `line_parts.describe(line_name: str, opts: dict, devices_cfg=None, arms_cfg=None) -> list[dict]` — ROS 없이 시험할 수 있는 노드 목록. 항목: `{"name", "script", "namespace", "params": [(key, value)], "extra": [..]}`. `opts` 키: `belt_mode`, `belt_port`, `address`, `pause_sec`, `auto`, `camera`, `cam_port`, `image_view`, `arms`("true"/"false").
    - `belt_mode == "exbox"` → `{"name": "cell", "script": "cell_node.py", params controller, line(라인 이름), arm(팔 없거나 `arms == "false"`면 `"none"`), pause_sec}`; `ms4220` → 지금처럼 `conveyor_node.py`.
    - 그 밖에 `block_bridge`(camera true일 때), `line_controller`(`--params-file`), `image_view`(`rqt_image_view`, image_view true일 때). 이름은 라인 이름을 붙여 겹치지 않게 한다(예: `cell_line2`).
  - `line_parts.actions(context, line_name: str) -> list` — `describe` 결과를 `ExecuteProcess`로 바꾼다. 지금 `giro_line.launch.py`의 `script()`·`sigterm_timeout="1"`을 옮긴다.
  - `giro_cell.launch.py` 인자: `lines`(쉼표로, 기본 `line1`), `arms`(기본 `true`), `camera`, `image_view`, `auto`, `belt_mode`(기본 `exbox`). 키보드 창은 띄우지 않는다. 같은 컨트롤러를 두 라인이 쓰거나 없는 라인 이름이면 "…"를 알리고 아무것도 띄우지 않는다.
  - `giro_line.launch.py`는 인자와 키보드 창 동작을 그대로 두고 노드 목록만 `line_parts.actions`로 만든다.

- [ ] **Step 1: 실패하는 시험 쓰기** (`tests/test_line_parts.py`)

```python
DEV = {"controllers": {"ctrl1": {"port": "/dev/a"}, "ctrl2": {"port": "/dev/b"}},
       "cameras": {"cam1": {"port": "/dev/c"}, "cam2": {"port": "/dev/d"}},
       "lines": {"line1": {"namespace": "", "controller": "ctrl1", "camera": "cam1", "params": "config/line.yaml"},
                 "line2": {"namespace": "line2", "controller": "ctrl2", "camera": "cam2", "params": "config/line2.yaml"}}}
ARMS = {"arms": {"arm1": {"controller": "ctrl1"}, "arm2": {"controller": "ctrl2"}}}
OPTS = {"belt_mode": "exbox", "belt_port": "", "address": "10", "pause_sec": "0.0", "auto": "false",
        "camera": "true", "cam_port": "", "image_view": "true", "arms": "true"}

class LinePartsTest(unittest.TestCase):
    def test_exbox_line_uses_cell_node_with_arm(self):
        nodes = {n["name"]: n for n in line_parts.describe("line2", OPTS, DEV, ARMS)}
        cell = nodes["cell_line2"]
        self.assertEqual((cell["script"], cell["namespace"]), ("cell_node.py", "line2"))
        self.assertIn(("controller", "ctrl2"), cell["params"]); self.assertIn(("arm", "arm2"), cell["params"])
        self.assertIn(("line", "line2"), cell["params"])
        self.assertEqual(set(nodes), {"cell_line2", "block_bridge_line2", "line_controller_line2", "image_view_line2"})

    def test_arms_false_and_ms4220(self):
        cell = line_parts.describe("line1", dict(OPTS, arms="false"), DEV, ARMS)[0]
        self.assertIn(("arm", "none"), cell["params"])
        self.assertEqual(line_parts.describe("line1", dict(OPTS, belt_mode="ms4220"), DEV, ARMS)[0]["script"],
                         "conveyor_node.py")
```

- [ ] **Step 2: 실패 확인** — 기대: `ModuleNotFoundError: line_parts` (시험은 `launch/`를 `sys.path`에 넣고 부른다).
- [ ] **Step 3: `line_parts.py` 구현, `giro_line.launch.py`를 그것으로 바꾸고, `giro_cell.launch.py` 작성.** 두 런치 파일은 `sys.path`에 저장소 폴더와 `launch/` 폴더를 넣고 `line_parts`를 부른다. `giro_line.launch.py` 머리 주석의 "띄우는 것"에 `cell_node.py`(exbox일 때)를 적는다. 다른 세션이 더한 `detect` 인자(카메라 스크립트 고르기)는 `line_parts`의 `opts`로 옮겨 두 런치가 같이 받는다.
- [ ] **Step 3b: 라인 짝을 시연 흐름에 맞춘다.** Lee에게 "원기둥 라인(line1) = arm2 컨트롤러(ctrl2) + cam1, 다각형 라인(line2) = arm1 컨트롤러(ctrl1) + cam2로 바꾼다"를 보여 주고 허락을 받은 뒤 `config/devices.json`의 `lines`에서 두 라인의 `controller`만 바꾼다(카메라·namespace·params는 그대로). 노트 칸에 날짜와 근거(시연 흐름)를 적는다. 허락이 없으면 이 단계를 건너뛰고 보고한다.
- [ ] **Step 4: 통과 확인** — 단위 시험 `OK`. 그리고 하드웨어 없이 파싱만 확인한다:
  - `ros2 launch launch/giro_cell.launch.py --show-args` → 인자 6개가 나온다.
  - `ros2 launch launch/giro_line.launch.py --show-args` → 지금과 같은 인자 목록.
- [ ] **Step 5: 커밋** — "라인 노드 목록을 line_parts로 모으고 여러 라인을 한 번에 띄우는 giro_cell.launch.py를 더한다."

---

### Task 6: ROS 대리 객체 (`arm_ros.py`)

**Files:**
- Create: `arm_ros.py`, `tests/test_arm_ros.py`
- Modify: `calib_arm.py` (`Blocks.add` 빼내기)

**Interfaces:**
- Consumes: `/armN/state|cmd|done`(Task 4), `devices.line_for_controller`, `mirobot.load_config`.
- Produces (calib_arm): `calib_arm.Blocks.add(text: str, now: float)` — `BLOCK_RE`로 읽어 `reads`에 넣는다. `Blocks.poll()`은 카메라 줄에서 `BLOCKS `로 시작하는 줄을 골라 앞말을 떼고 `add`를 부른다. 빈 문자열은 "블럭 없음" 한 번으로 넣는다.
- Produces:
  - `RosLink()` — `rclpy.init()`(이미 되어 있으면 건너뜀), 노드 `"arm_tool"`, 백그라운드 실행 스레드. `.node`, `.close()`.
  - `RosArm(link, cfg, name)` — `mirobot.Arm`과 같은 쪽 이름과 메서드:
    - `.name`, `.label`, `.ctrl.pop_messages() -> list[str]` (거절·실패한 `done`의 이유와 `state.log`의 새 줄)
    - `status() -> dict | None` — 마지막 `/armN/state`를 `mirobot.parse_status`와 같은 모양(`state`, `joints`, `d`, `pose`, `pump`)으로. 1.0초 넘게 안 왔으면 None. `job`이 있으면 `state`를 `"Run"`으로.
    - `jog(dx, dy, dz, dc, feed)` → `{"op": "jog", …}`; `jog_joint(joint, deg, feed)` → `{"op": "jog_joint", "joint", "deg"}`(feed는 노드가 설정에서 정한다); `goto(target, safe_z, feed)` → `{"op": "move", "pose": target}` 한 번(안전 높이는 노드가 그 팔 설정으로 정한다); `move_to(pose, feed)` → `goto`와 같다; `pump(mode)`; `home()`; `resume()`; `belt(mm)` → 그 팔 라인의 `conveyor/move`(namespace는 `line_for_controller`).
    - `send(cmd: dict) -> str` — `id`를 붙여 보내고 그 `id`를 돌려준다. `wait_done(id, timeout) -> dict | None`.
  - `open_ros_arms(cfg, only=None) -> tuple[RosLink, dict[str, RosArm]]`.
  - `RosBlocks(link, namespace: str)` — `calib_arm.Blocks`와 같은 `poll()`, `latest()`, `stable()`. `/blocks` 문자열을 받아 `Blocks.add(text, now)`(Task 7)로 넣는다.

- [ ] **Step 1: 실패하는 시험 쓰기** (`tests/test_arm_ros.py`, rclpy 없으면 건너뜀). Task 4처럼 가짜 시리얼 `CellNode`를 같은 프로세스에서 띄운다.

```python
    def test_status_matches_fake_pose(self):
        st = wait(lambda: arm.status())
        self.assertEqual(st["state"], "Idle"); self.assertAlmostEqual(st["pose"]["x"], 198.67, places=1)

    def test_goto_sends_single_move_job(self):
        cid = arm.goto({"x": 220.0, "y": 0.0, "z": 150.0, "a": 0.0, "b": 0.0, "c": 0.0}, 150.0, 2000)
        self.assertTrue(arm.wait_done(cid, 5.0)["ok"])

    def test_rejection_reaches_pop_messages(self):
        cfg_without_safe_z()            # 가짜 설정에서 safe_z_mm을 비운다
        arm.goto(POSE, None, 2000)
        self.assertTrue(any("안전 높이" in m for m in wait(lambda: arm.ctrl.pop_messages())))

    def test_stale_state_is_none(self):
        stop_cell_node(); time.sleep(1.2)
        self.assertIsNone(arm.status())

    def test_blocks_add_parses_line(self):          # rclpy 없이도 돈다
        b = calib_arm.Blocks(None, lambda s: None)
        b.add("RED@160,120 BLUE@80,90", 1.0)
        self.assertEqual(b.latest(), [("RED", 160, 120), ("BLUE", 80, 90)])
        b.add("", 1.1); self.assertEqual(b.latest(), [])
```

- [ ] **Step 2: 실패 확인** — 기대: `ModuleNotFoundError: arm_ros`.
- [ ] **Step 3: `arm_ros.py` 구현.** `goto`/`jog` 등은 보낸 `id`를 돌려준다(Teleop은 돌려준 값을 쓰지 않는다).
- [ ] **Step 4: 통과 확인** — 기대: `OK`.
- [ ] **Step 5: 커밋** — "조종·보정 도구가 ROS로 팔을 다루게 RosArm·RosBlocks를 더한다."

---

### Task 7: 조종·보정 도구에 `--ros`와 팔마다 높이 값

**Files:**
- Modify: `arm_teleop.py`, `calib_arm.py`, `mirobot.py`(`DEFAULT_CONFIG`의 `belt_arm` 지움), `config/arms.json`(팔 칸에 `safe_z_mm`·`z_min_mm`·`pick_z_mm`을 null로 더하고 맨 위 `belt_arm`을 지움)
- Create: `tests/test_tools.py`

**Interfaces:**
- Consumes: `mirobot.arm_setting`, `Arm.goto`, `arm_ros.open_ros_arms/RosBlocks`.
- Produces:
  - `Teleop`: `safe_z_mm`·`z_min_mm`을 `arm_setting(self.cfg, self.arm.name, …)`으로 읽는다. `poll()`은 `cfg["arms"]`까지 다시 읽는다. `goto()`는 `self.arm.goto(target, safe_z, feed)` 한 번. `set_safe_z()`는 `cfg["arms"][팔]["safe_z_mm"]`에 쓴다. `belt()`는 늘 그 칸의 팔(`self.arm.belt(mm)`, 그 팔 컨트롤러의 D축)로 보낸다. `belt_arm` 설정과 그 안내 문구는 없앤다(`mirobot.DEFAULT_CONFIG`, `arm.md`의 설명도).
  - `Calib.go()`는 `self.arm.goto(...)`. `ask_move()`의 높이 값도 `arm_setting`.
  - `arm_teleop.py --ros`, `calib_arm.py --ros`: 포트·카메라를 열지 않고 `open_ros_arms`와 `RosBlocks`(그 팔 라인의 namespace)를 쓴다. 노드가 없으면(상태가 2초 동안 안 오면) "컨트롤러 노드가 없다. cell.sh로 띄웠는지 본다"를 찍고 1로 끝낸다. 끝낼 때 `link.close()`.

- [ ] **Step 1: 실패하는 시험 쓰기** (`tests/test_tools.py`). 가짜 팔 객체(메서드 호출만 기록)와 가짜 터미널(`say`만 기록)로 `Teleop`을 만든다.

```python
    def test_goto_calls_arm_goto_once_with_arm_safe_z(self):
        cfg = {"feed_mm_min": 2000, "safe_z_mm": 150.0, "arms": {"arm1": {"safe_z_mm": 120.0}}}
        tele = make_teleop(cfg, ask_answer="rework")
        tele.goto()
        self.assertEqual(tele.arm.calls, [("goto", POSES["rework"]["pose"], 120.0, 2000)])

    def test_set_safe_z_writes_arm_entry(self):
        tele = make_teleop(cfg_with_two_arms(), status_z=133.3)
        tele.set_safe_z()
        saved = saved_config()
        self.assertEqual(saved["arms"]["arm1"]["safe_z_mm"], 133.3)
        self.assertNotEqual(saved.get("safe_z_mm"), 133.3)

    def test_belt_key_uses_own_arm(self):
        tele = make_teleop(cfg_with_two_arms(), start="arm2", only=True)
        tele.on_key(",")
        self.assertEqual((tele.arm.name, tele.arm.calls[-1]), ("arm2", ("belt", -10.0)))
```

`make_teleop`·`saved_config`는 `mirobot.ARMS_CONFIG`와 `arm_teleop.POSES`를 임시 폴더로 돌려놓는 시험 도우미다.

- [ ] **Step 2: 실패 확인** — 기대: 단언 실패(`goto`가 `move_to` 세 번으로 기록됨, 안전 높이가 맨 위 칸에 저장됨).
- [ ] **Step 3: 구현.** 키 목록(`KEY_HELP`)과 키는 바꾸지 않는다. `--ros`의 도움말 문구: "포트 대신 cell.sh로 띄운 컨트롤러 노드를 거친다". 머리 주석에 `--ros` 사용 예를 더한다. 스크래치패드의 `test_calib.py`(직접 모드 보정 끝까지)가 여전히 통과하는지 같이 돌린다: `python3 /tmp/claude-1000/-home-lee-giro/cbf06b64-4c36-48fe-ac9d-582dfdec5d96/scratchpad/test_calib.py "$(mktemp -d)"` (스크래치패드가 지워졌으면 건너뛰고 그렇다고 보고한다).
- [ ] **Step 4: 통과 확인** — 단위 시험 `OK`, `python3 arm_teleop.py --keys`가 그대로 뜬다.
- [ ] **Step 5: 커밋** — "조종·보정 도구가 --ros로 컨트롤러 노드를 거치고, 높이 값을 팔마다 둔다."

---

### Task 8: 집어서 놓기 명령줄 도구 (`arm_cmd.py`)

**Files:**
- Create: `arm_cmd.py`, `tests/test_arm_cmd.py`

**Interfaces:**
- Consumes: `arm_ros.RosLink/RosArm/RosBlocks`, `arm_calib.load/calib_path/pixel_to_arm`, `mirobot.arm_setting/load_config/save_config`, `arm_teleop.load_poses`, `devices.line_for_controller`.
- Produces:
  - 명령줄:
    - `python3 arm_cmd.py <팔> pick <자리|블럭> place <자리>` — 대상과 좌표·높이를 보여 주고 `y`를 받으면 보낸다. `done`을 최대 60초 기다려 "끝" 또는 거절 이유를 찍는다. 종료 코드 0(성공) / 1(거절·실패·취소).
    - `python3 arm_cmd.py <팔> pick-z` — `/armN/state`의 지금 Z를 그 팔의 `pick_z_mm`으로 `arms.json`에 저장한다(팔을 움직이지 않는다).
    - `python3 arm_cmd.py <팔> tag <자리> <라인|none>` — 저장한 자리가 어느 라인의 벨트 위인지 `arm_poses.json`의 그 자리에 `"belt"`로 적거나 지운다(팔을 움직이지 않는다). 예: arm2의 다각형 놓는 자리는 `line2`, 롤러 자리는 `line1`.
  - 순수 함수(시험 대상):
    - `pick_spec(arg: str, poses: dict, blocks: list | None, calib: dict | None, pick_z: float | None, camera_line: str | None) -> dict` — `{"name": …}` 또는 `{"x", "y", "z", "belt": camera_line}`(`camera_line`이 None이면 `belt`를 넣지 않는다). 거절은 `ValueError`(이유): 없는 자리, 블럭 0개·2개 이상, 보정 파일 없음, `pick_z_mm` 없음.
    - `set_tag(poses: dict, arm: str, name: str, line: str | None) -> dict` — 고친 자리 사전. 없는 자리는 `ValueError`.
    - `describe(cmd: dict) -> str` — 확인 화면 한 줄, 예: "arm1: 블럭 RED → X 230.4 Y 10.2 Z 55.0 집어서 rework에 놓는다".
  - "블럭"은 `RosBlocks.stable()`(1초 동안 하나만, 3 px 안)을 쓴다. 2초 안에 안정되지 않으면 "블럭이 흔들리거나 여러 개다"로 끝낸다. `물건`도 같은 뜻으로 받는다. 런치를 `detect:=obj`로 띄우면 카메라가 `camera-obj.py`의 `OBJ@x,y`를 내는데, 줄 형식이 블럭과 같아 그대로 쓴다.

- [ ] **Step 1: 실패하는 시험 쓰기** (`tests/test_arm_cmd.py`)

```python
    def test_named_pick(self):
        self.assertEqual(arm_cmd.pick_spec("집는자리", {"집는자리": {"pose": P}}, None, None, None, "line1"), {"name": "집는자리"})

    def test_block_pick_converts_with_calibration_and_pick_z(self):
        spec = arm_cmd.pick_spec("블럭", {}, [("RED", 160, 120)], IDENTITY_CALIB, 55.0, "line1")
        self.assertEqual((round(spec["x"], 1), round(spec["y"], 1), spec["z"], spec["belt"]), (160.0, 120.0, 55.0, "line1"))

    def test_block_pick_refusals(self):
        for blocks, calib, z, word in [([], IDENTITY_CALIB, 55.0, "블럭"), ([("RED", 1, 1), ("BLUE", 2, 2)], IDENTITY_CALIB, 55.0, "블럭"),
                                       ([("RED", 1, 1)], None, 55.0, "보정"), ([("RED", 1, 1)], IDENTITY_CALIB, None, "pick_z_mm")]:
            with self.assertRaises(ValueError) as ctx:
                arm_cmd.pick_spec("블럭", {}, blocks, calib, z, "line1")
            self.assertIn(word, str(ctx.exception))

    def test_set_tag(self):
        poses = {"arm2": {"poly_drop": {"pose": P}}}
        self.assertEqual(arm_cmd.set_tag(poses, "arm2", "poly_drop", "line2")["arm2"]["poly_drop"]["belt"], "line2")
        self.assertNotIn("belt", arm_cmd.set_tag(poses, "arm2", "poly_drop", None)["arm2"]["poly_drop"])
        with self.assertRaises(ValueError):
            arm_cmd.set_tag(poses, "arm2", "없는자리", "line2")
```

`IDENTITY_CALIB`는 행렬이 단위 행렬인 보정 사전(`{"fit": {"matrix": [[1,0,0],[0,1,0],[0,0,1]], "range": …}}`).

- [ ] **Step 2: 실패 확인** — 기대: `ModuleNotFoundError: arm_cmd`.
- [ ] **Step 3: `arm_cmd.py` 구현.** `y` 말고 다른 키면 "취소"를 찍고 1로 끝낸다. 표준 입력이 터미널이 아니면 보내지 않고 끝낸다.
- [ ] **Step 4: 통과 확인** — 기대: `OK`.
- [ ] **Step 5: 커밋** — "확인을 받고 집어서 놓기를 시키는 arm_cmd.py를 더한다."

---

### Task 9: 띄우기 전 점검과 `cell.sh`, 문서

**Files:**
- Create: `cell_check.py`, `cell.sh`, `tests/test_cell_check.py`
- Modify: `arm.md`(새 절 "셀 한 번에 띄우기"), `README.md`(한 줄)

**Interfaces:**
- Consumes: `devices.load/line/resolve`, `mirobot.load_config/arm_for_controller`.
- Produces:
  - `cell_check.holders(dev: str, proc_root: str = "/proc") -> list[tuple[int, str]]` — `dev`의 실제 경로(`os.path.realpath`)를 연 프로세스의 (pid, 명령줄 앞 80자). `/proc/<pid>/fd/*` 링크만 읽는다. 포트를 열지 않는다. 읽을 수 없는 pid는 건너뛴다.
  - `cell_check.check(lines: list[str], proc_root="/proc") -> list[str]` — 문제마다 한 줄. 없는 라인 이름, 꽂히지 않은 장치(`resolve` 실패 문구 그대로), 두 라인이 같은 컨트롤러, 포트를 쥔 프로그램("ctrl1을 pid 1234 python3 arm_teleop.py --arm arm1이 쓰고 있다. 끈다").
  - `python3 cell_check.py lines:=line1,line2` — 문제가 없으면 "점검 통과"와 0, 있으면 줄마다 찍고 1.
  - `cell.sh [lines:=…] [다른 ros2 launch 인자]`:
    - 세션 이름 `giro_cell`. 같은 세션이 있으면 붙는다(`=` 정확히 맞추기).
    - 점검을 먼저 돌려 실패하면 tmux를 만들지 않고 1로 끝낸다.
    - 위 칸: `ros2 launch launch/giro_cell.launch.py <인자>`. 아래 왼쪽: 라인마다 `conveyor_teleop.py`(그 라인 namespace). 아래 오른쪽: 팔마다 `arm_teleop.py --ros --arm armN --only`. 칸 제목, `mouse on`, `pane-border-format`은 `arm.sh`처럼 칸 id로 설정한다.
    - 벨트 칸에서 `q` → 런치 칸에 Ctrl+C → 3초 뒤 세션 닫기(`giro_line.sh`와 같음). 런치가 스스로 끝나도 "엔터를 누르면 닫는다" 뒤에 세션을 닫는다. 팔 칸 `q`는 그 칸만 닫힌다.

- [ ] **Step 1: 실패하는 시험 쓰기** (`tests/test_cell_check.py`). 임시 폴더에 가짜 `/proc`을 만든다: `123/fd/3 → /dev/ttyUSB0`(대상이 없는 링크여도 된다), `123/cmdline`은 `b"python3\0arm_teleop.py\0--arm\0arm1\0"`.

```python
    def test_holders_finds_process_by_fd_link(self):
        self.assertEqual(cell_check.holders("/dev/ttyUSB0", self.proc), [(123, "python3 arm_teleop.py --arm arm1")])
        self.assertEqual(cell_check.holders("/dev/ttyUSB9", self.proc), [])

    def test_check_reports_unknown_line(self):
        problems = cell_check.check(["line1", "line9"], self.proc)
        self.assertTrue(any("line9" in p for p in problems))
```

- [ ] **Step 2: 실패 확인** — 기대: `ModuleNotFoundError: cell_check`.
- [ ] **Step 3: `cell_check.py`와 `cell.sh` 구현, 문서 작성.**
  - `arm.md` 새 절: 띄우기(`./cell.sh`, `./cell.sh lines:=line1,line2`), 칸 배치, 팔 칸 `u → y`/`h → y`, `arm_cmd.py` 사용 예와 `pick-z` 기록 순서, `calib_arm.py --ros`, 팔 토픽과 JSON 칸, 벨트 잡기 규칙(번갈이는 없음), 집어서 놓기 단계.
  - `arm.md` "다음 단계"의 "라인 연결…검토한다" 줄을 이 절을 가리키게 고친다.
  - `README.md`의 팔 문단에 "셀 전체는 `cell.sh`(arm.md)"를 한 줄 더한다.
- [ ] **Step 4: 통과 확인** — 단위 시험 `OK`, `bash -n cell.sh` 오류 없음, 장치 없이 `python3 cell_check.py lines:=line1`이 무엇이 없는지 찍고 1로 끝난다(포트를 열지 않는다).
- [ ] **Step 5: 커밋** — "띄우기 전 점검과 셀 tmux 창(cell.sh)을 더하고 사용법을 arm.md에 적는다."

---

### Task 10: 실물 확인 (Lee 앞에서)

자동으로 하지 않는다. 단계마다 Lee에게 무엇을 할지 말하고 허락을 받은 뒤 한다. 각 단계 결과(된 것, 안 된 것, 로그)를 `arm.md`의 "확인한 것"에 날짜와 함께 적는다.

- [ ] **Step 1:** 다른 도구(`arm.sh`, `giro_line.sh`, 보정 도구, OpenMV IDE)를 끈 것을 Lee와 확인 → `./cell.sh` → 두 팔 칸에 상태가 나오는지. `Hold`면 Lee가 `u → y`, `Alarm`이면 Lee가 `h → y`.
- [ ] **Step 2:** 팔이 서 있을 때 벨트 칸에서 벨트를 돌리고 세운다.
- [ ] **Step 3:** 팔 칸에서 조그 한 칸, 저장한 자리로 가기(`g`). 그 전에 팔마다 `t`로 안전 높이, `arms.json`에 `z_min_mm`을 Lee와 정한다.
- [ ] **Step 4:** 블럭 하나로 `arm_cmd.py <팔> pick-z`(컵 끝을 블럭 윗면에 대 둔 상태) → `arm_cmd.py <팔> pick 블럭 place <자리>`. `feed_mm_min`은 처음에 1000 이하로.
- [ ] **Step 5:** 같은 컨트롤러의 벨트를 돌린 채 팔에 이동을 시켜, 둘이 어떻게 움직이는지 본다(펌웨어가 차례로 실행해 벨트가 멈칫하는지, 같이 움직이는지). 결과를 `arm.md`에 적는다. 같이 움직인다면 롤러 벨트 위에 놓을 때도 벨트를 잡아야 하니 Lee와 규칙을 다시 정한다.
- [ ] **Step 5b:** `./cell.sh lines:=line1,line2`로 두 라인을 띄우고, arm2의 다각형 놓는 자리를 `arm_cmd.py arm2 tag <자리> line2`로 표시한 뒤, 다각형 벨트를 돌려 둔 채 arm2에 그 자리로 놓기를 시킨다. 벨트가 먼저 서고, 작업이 끝나면 원래 속도로 다시 도는지 본다.
- [ ] **Step 6:** `calib_arm.py --ros --arm <팔>`로 점 몇 개를 모으며 rqt 화면이 나오는지.
- [ ] **Step 7:** 커밋 규칙대로 `arm.md` 기록을 커밋한다.
