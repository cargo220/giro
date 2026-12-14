# cam1 카메라·위 조명 보정 확인 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 현장에서 몇 분 안에 cam1 이동과 위 조명 변화를 재서 알리고, 카메라 이동만큼 셀 좌표를 옮기는 `light_calib.py`를 만든다.

**Architecture:** 한 파일(`light_calib.py`)에 화면 읽기·표지 맞추기·판정·설정 옮기기·명령을 둔다. 조명 판정은 `cylinder_ad.health_for`를 늦게 불러 쓰고(torch가 필요할 때만), 카메라 쪽은 OpenCV·NumPy만 쓴다.

**Tech Stack:** Python 3, OpenCV, NumPy, unittest. 선택: torch(조명 판정), rclpy(`--topic`), camera_link(`--snap`).

**Spec:** `docs/superpowers/specs/2026-12-14-light-calib-design.md`

## Global Constraints

- 새 파일만 더한다. `cell_jobs.py`, `capture_dataset.py`, `dataset_meta.py`, `arm_cmd.py`, `line_controller_node.py`, `tests/test_cell_jobs.py`, `tests/test_capture_*.py`, `docs/2026-12-11-field-checklist.md`는 건드리지 않는다.
- 설정 파일은 `fix --apply`에서 y를 받은 뒤에만 쓰고, 쓰기 전 사본을 `state/light_calib_backup/<시각>/`에 둔다.
- 화면 좌표는 원래 화면 320×240 px. 카메라 한계 1.5 px·0.5° / 6 px·1.5°, 맞은 표지 6개 이상. 초점 비 0.5 / 0.12.
- 모든 출력 글은 한국어. `python3 -m unittest discover -s tests`가 통과해야 한다.

## Review Focus

- 표지가 거의 안 맞는 화면(카메라를 크게 옮김, 렌즈를 가림): 이동값을 내지 않고 "다시 맞춰야 함" → `test_no_landmarks_is_redo`.
- 셀 화면처럼 찾는 영역 테두리가 그려진 사진: 테두리가 표지로 뽑혀 이동 0으로 끌리지 않는다 → `test_drawn_roi_does_not_pin_motion`.
- 격자가 그려진 640×480 스냅: 반으로 줄이고 격자를 메운다 → `test_grid_snap_is_cleaned`.
- line.yaml을 쓸 때 주석·다른 줄이 그대로 남는다 → `test_line_yaml_keeps_comments`.
- `health_for`나 모델이 없을 때 조명은 "모름", 카메라 결과는 그대로 → `test_light_unknown_without_model`.

---

### Task 1: 화면 읽기와 카메라 이동

**Files:** Create `light_calib.py`, `tests/test_light_calib.py`

**Interfaces (Produces):**
- `load_scene(path) -> Scene` (`Scene.rgb` 240×320×3 uint8, `Scene.std` 또는 None, `Scene.frames` 수, `Scene.source`, `Scene.time`). 폴더면 PNG들의 가운데값, 640×480이면 반으로 줄이고 격자를 메운다. 찾는 영역 테두리(`roi_outlines`)는 메운다.
- `pick_landmarks(scene, n=14) -> list[(x, y)]`
- `match_landmarks(ref_rgb, cur_rgb, pts) -> list[(x, y, dx, dy, score)]`
- `fit_motion(matches) -> dict | None` (`A` 2×3, `inliers` bool 목록, `rot_deg`, `scale`)
- `apply_motion(A, (u, v)) -> (u, v)`
- `camera_verdict(motion, n_landmarks, at=(199, 193), sharp=None) -> dict` (`status` ok|warn|redo, `dx_px`, `dy_px`, `rot_deg`, `scale`, `matched`, `landmarks`, `sharp_ratio`, `why`)

- [ ] 합성 시험: 데이터셋 가운데값 화면을 (2.5, −4.0) px·0.8° 옮긴 화면에서 벨트 가운데 이동을 0.5 px 안, 회전을 0.2° 안에서 되찾는다(`test_synthetic_shift`), 표지 없는 화면은 redo(`test_no_landmarks_is_redo`), 테두리 그린 화면(`test_drawn_roi_does_not_pin_motion`), 격자 스냅(`test_grid_snap_is_cleaned`).
- [ ] 실패 확인 → 구현 → 통과.

### Task 2: 설정 값 읽기·옮기기·쓰기

**Interfaces (Produces):**
- `read_values(root=ROOT) -> dict` (`obj_roi` [x,y,w,h], `center` [x,y], `view_enter`, `view_exit`, `camera_refs` {"arm/자세": [u, v]})
- `propose(A, values, only=("roi","center","ref")) -> dict` (같은 꼴, ROI는 크기를 두고 가운데 이동을 반올림, view는 ROI에서 다시 셈, center는 0.1 px, camera_ref는 정수)
- `write_values(new, root=ROOT, backup_dir) -> list[str]` 바뀐 파일

- [ ] 시험: 임시 폴더에 사본을 두고 `test_propose_shift`(4 px 위로 옮기면 ROI y 148, view 230/148, center y 189), `test_line_yaml_keeps_comments`, `test_camera_json_both_scripts`, `test_arm_poses_only_line1_refs`, `test_fix_needs_yes`.

### Task 3: 조명

**Interfaces (Produces):**
- `light_health(folder, part_type) -> dict` (`status` ok|warn|bad|unknown, 바퀴별 `health`, `why`)
- `band_ref(folder) -> dict` (가운데값 최소 채널 그림, 띠 상자, 벨트 밝기, 장면)
- `band_similarity(ref, cur_low, motion) -> dict` (`similarity`, `band_dx_px`, `band_dy_px`)

- [ ] 시험(자료가 있을 때만): 새 M1 두 바퀴 닮음 ≥0.9, 옛↔새 M1 닮음 <0.75, `test_light_unknown_without_model`.

### Task 4: 명령·기록·그림

- `ref --camera/--light`, `check [입력] [--ref] [--type] [--snap|--topic] [--frames]`, `fix [--only] [--apply]`. `state/light_check.json`, `state/light_check-scene.png`, `captures/light-check-<시각>.png`.
- [ ] 시험: `test_check_writes_state`(임시 폴더, 합성 화면).

### Task 5: 실제 자료 확인과 문서

- [ ] 12-10 ↔ 12-14 스냅, 옛 ↔ 새 묶음을 돌려 숫자를 남기고, `docs/2026-12-14-light-calib.md`에 현장 순서를 쓴다. 전체 시험을 돌린다.
