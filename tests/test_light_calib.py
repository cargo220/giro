import json
import shutil
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

import light_calib as lc

ROOT = Path(__file__).resolve().parent.parent
# 12-14 새 조명·옛 cam1 보드 M1 두 바퀴. 2026-12-15 새 보드 사진을 찍으며 dataset/frames에서 이리로 옮겼다
NEW_M1 = Path("/home/lee/giro-data/frames-cam1-337A32693233/M1")
OLD_M1 = Path("/home/lee/backups/giro-dataset-discarded-20261214-1812/frames/M1")
SNAP_1210 = ROOT / "captures" / "snap-20261210-133204-empty-newroi.png"
SNAP_1214 = ROOT / "captures" / "snap-20261214-185048-cam1-new.png"
OLD_BOARD = "cam1_337A32693233"     # 12-14 저녁 보드를 바꾸기 전 cam1의 원기둥 찾기 값(config/cylinder.json)


def synth_rgb(seed=1):
    """모서리가 많은 합성 화면(320×240). 벨트 자리(BELT_BOX)와 왼쪽 탁자에는 무늬를 두지 않는다."""
    rng = np.random.default_rng(seed)
    img = np.full((240, 320, 3), 45, np.uint8)
    for _ in range(40):
        x, y = int(rng.integers(64, 300)), int(rng.integers(20, 128))
        w, h = int(rng.integers(6, 22)), int(rng.integers(6, 18))
        v = int(rng.integers(90, 230))
        cv2.rectangle(img, (x, y), (x + w, y + h), (v, v, v - 20), -1)
    for x, y in [(300, 170), (300, 210), (75, 200), (70, 160)]:
        cv2.rectangle(img, (x - 6, y - 5), (x + 6, y + 5), (200, 200, 190), -1)
    img = cv2.GaussianBlur(img, (0, 0), 0.8)
    noise = rng.normal(0, 2.0, img.shape)
    return np.clip(img + noise, 0, 255).astype(np.uint8)


def similarity_matrix(dx, dy, deg, about=(160.0, 120.0)):
    M = cv2.getRotationMatrix2D(about, -deg, 1.0)       # 화면 y가 아래라 시계 방향을 +로
    M[0, 2] += dx
    M[1, 2] += dy
    return M


def warp(rgb, M):
    return cv2.warpAffine(rgb, M, (320, 240), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)


class CameraMotionTest(unittest.TestCase):
    def check_recovers(self, M, ref_rgb=None):
        ref = lc.Scene(synth_rgb() if ref_rgb is None else ref_rgb)
        cur = lc.Scene(warp(ref.rgb, M))
        pts = lc.pick_landmarks(ref)
        self.assertGreaterEqual(len(pts), 8)
        motion = lc.fit_motion(lc.match_landmarks(ref.rgb, cur.rgb, pts))
        self.assertIsNotNone(motion)
        at = (199.0, 193.0)
        want = M @ np.array([at[0], at[1], 1.0])
        got = lc.apply_motion(motion["A"], at)
        self.assertLess(abs(got[0] - want[0]), 0.5)
        self.assertLess(abs(got[1] - want[1]), 0.5)
        return motion

    def test_synthetic_shift(self):
        motion = self.check_recovers(similarity_matrix(2.5, -4.0, 0.8))
        self.assertAlmostEqual(motion["rot_deg"], 0.8, delta=0.2)
        v = lc.camera_verdict(motion, 14)
        self.assertEqual(v["status"], "warn")

    def test_no_motion_is_ok(self):
        motion = self.check_recovers(similarity_matrix(0, 0, 0))
        v = lc.camera_verdict(motion, 14)
        self.assertEqual(v["status"], "ok")
        self.assertLess(abs(v["dx_px"]) + abs(v["dy_px"]), 0.3)

    def test_big_shift_is_redo(self):
        motion = self.check_recovers(similarity_matrix(-9.0, 5.0, 0.0))
        self.assertEqual(lc.camera_verdict(motion, 14)["status"], "redo")

    def test_no_landmarks_is_redo(self):
        ref = lc.Scene(synth_rgb())
        flat = lc.Scene(np.full((240, 320, 3), 50, np.uint8))
        pts = lc.pick_landmarks(ref)
        motion = lc.fit_motion(lc.match_landmarks(ref.rgb, flat.rgb, pts))
        v = lc.camera_verdict(motion, len(pts))
        self.assertEqual(v["status"], "redo")
        self.assertIsNone(v["dx_px"])

    def test_drawn_roi_does_not_pin_motion(self):
        """셀 화면에는 찾는 영역 테두리가 늘 같은 자리에 그려진다. 그 테두리가 이동을 0으로 끌면 안 된다."""
        base = synth_rgb(3)
        x, y, w, h = lc.DEFAULT_ROI
        M = similarity_matrix(0.0, -4.0, 0.0)
        ref_rgb = base.copy()
        cur_rgb = warp(base, M)
        for im in (ref_rgb, cur_rgb):
            cv2.rectangle(im, (x, y), (x + w - 1, y + h - 1), (128, 128, 128), 1)
        ref = lc.Scene(lc.clean_overlays(ref_rgb))
        cur = lc.Scene(lc.clean_overlays(cur_rgb))
        motion = lc.fit_motion(lc.match_landmarks(ref.rgb, cur.rgb, lc.pick_landmarks(ref)))
        got = lc.apply_motion(motion["A"], (199.0, 193.0))
        self.assertAlmostEqual(got[1] - 193.0, -4.0, delta=0.5)

    def test_grid_snap_is_cleaned(self):
        """camera_snap.py --grid로 찍은 640×480 스냅은 반으로 줄이고 격자를 메운다."""
        import camera_snap
        base = synth_rgb(5)
        big = cv2.resize(cv2.cvtColor(base, cv2.COLOR_RGB2BGR), None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
        camera_snap.draw_grid(big)
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "snap-20261214-185048-x.png"
            cv2.imwrite(str(p), big)
            sc = lc.load_scene(p)
        self.assertEqual(sc.rgb.shape, (240, 320, 3))
        diff = np.abs(sc.rgb.astype(int) - base.astype(int)).mean(axis=2)
        self.assertLess(float(diff[:, 100].mean()), 12.0)            # 격자 선 자리도 메웠다
        self.assertLess(float(np.median(diff)), 2.0)
        self.assertEqual(sc.time, "2026-12-14T18:50:48")

    def test_sharpness_drops_when_blurred(self):
        ref = lc.Scene(synth_rgb())
        pts = lc.pick_landmarks(ref)
        same = lc.fit_motion(lc.match_landmarks(ref.rgb, ref.rgb, pts))
        blurred = cv2.GaussianBlur(ref.rgb, (0, 0), 2.0)
        mb = lc.fit_motion(lc.match_landmarks(ref.rgb, blurred, pts))
        s_same = lc.sharpness_ratio(ref.rgb, ref.rgb, same)
        s_blur = lc.sharpness_ratio(ref.rgb, blurred, mb)
        self.assertAlmostEqual(s_same, 1.0, delta=0.05)
        self.assertLess(s_blur, 0.5)


CONFIGS = ("config/line.yaml", "config/camera.json", "config/arm_poses.json")
SHIFT_UP = [[1.0, 0.0, 0.0], [0.0, 1.0, -4.4]]


def make_root(tmp):
    """설정 파일 사본을 둔 임시 폴더."""
    root = Path(tmp)
    (root / "config").mkdir()
    for name in ("config/line.yaml", "config/camera.json", "config/arm_poses.json", "camera-obj.py", "camera-color.py"):
        shutil.copy(ROOT / name, root / name)
    return root


class ValuesTest(unittest.TestCase):
    def test_read_values(self):
        with tempfile.TemporaryDirectory() as d:
            root = make_root(d)
            v = lc.read_values(root)
        self.assertEqual(len(v["obj_roi"]["camera-obj.py"]), 4)
        self.assertEqual(set(v["obj_roi"]), {"camera-obj.py", "camera-color.py"})
        self.assertEqual(len(v["center"]), 2)
        self.assertIn("view_enter", v)
        for key, uv in v["camera_refs"].items():
            self.assertIn("/", key)
            self.assertEqual(len(uv), 2)

    def test_propose_shift(self):
        base = {"obj_roi": {"camera-obj.py": [95, 152, 182, 83], "camera-color.py": [95, 152, 182, 83]},
                "center": [199.0, 193.0], "view_enter": 234.0, "view_exit": 152.0,
                "camera_refs": {"arm2/pick_cyl": [198, 192]}}
        A = np.array([[1.0, 0.0, -0.3], [0.0, 1.0, -4.4]])
        new = lc.propose(A, base)
        self.assertEqual(new["obj_roi"]["camera-obj.py"], [95, 148, 182, 83])
        self.assertEqual(new["obj_roi"]["camera-color.py"], [95, 148, 182, 83])
        self.assertEqual((new["view_enter"], new["view_exit"]), (230.0, 148.0))
        self.assertEqual(new["center"], [198.7, 188.6])
        self.assertEqual(new["camera_refs"]["arm2/pick_cyl"], [198, 188])
        only = lc.propose(A, base, only=("roi", "center"))
        self.assertEqual(only["camera_refs"]["arm2/pick_cyl"], [198, 192])

    def test_line_yaml_keeps_comments(self):
        with tempfile.TemporaryDirectory() as d:
            root = make_root(d)
            before = (root / "config/line.yaml").read_text(encoding="utf-8")
            v = lc.read_values(root)
            new = dict(v, center=[198.7, 188.6], view_enter=230.0, view_exit=148.0)
            lc.write_values(new, root, Path(d) / "bak")
            after = (root / "config/line.yaml").read_text(encoding="utf-8")
            v2 = lc.read_values(root)
        self.assertEqual(v2["center"], [198.7, 188.6])
        self.assertEqual((v2["view_enter"], v2["view_exit"]), (230.0, 148.0))
        b, a = before.splitlines(), after.splitlines()
        self.assertEqual(len(b), len(a))
        changed = [(x, y) for x, y in zip(b, a) if x != y]
        self.assertEqual(len(changed), 4)
        for x, y in changed:                                        # 줄 끝 주석은 그대로다
            self.assertEqual(x.partition("#")[2], y.partition("#")[2])

    def test_camera_json_both_scripts_and_backup(self):
        with tempfile.TemporaryDirectory() as d:
            root = make_root(d)
            before = json.loads((root / "config/camera.json").read_text(encoding="utf-8"))
            v = lc.read_values(root)
            roi = {"camera-obj.py": [95, 148, 182, 83], "camera-color.py": [95, 148, 182, 83]}
            changed = lc.write_values(dict(v, obj_roi=roi), root, Path(d) / "bak")
            after = json.loads((root / "config/camera.json").read_text(encoding="utf-8"))
            backups = sorted(p.name for p in (Path(d) / "bak").rglob("*") if p.is_file())
        for s in ("camera-obj.py", "camera-color.py"):
            self.assertEqual(after["scripts"][s]["cam1"]["OBJ_ROI"], [95, 148, 182, 83])
            self.assertEqual(after["scripts"][s]["defaults"], before["scripts"][s]["defaults"])
            self.assertEqual(after["scripts"][s].get("cam2"), before["scripts"][s].get("cam2"))
        self.assertEqual(after["note"], before["note"])
        self.assertIn("camera.json", " ".join(changed))
        self.assertIn("camera.json", backups)

    def test_arm_poses_only_line1_refs(self):
        with tempfile.TemporaryDirectory() as d:
            root = make_root(d)
            before = json.loads((root / "config/arm_poses.json").read_text(encoding="utf-8"))
            v = lc.read_values(root)
            refs = {k: [uv[0] + 1, uv[1] - 4] for k, uv in v["camera_refs"].items()}
            lc.write_values(dict(v, camera_refs=refs), root, Path(d) / "bak")
            after = json.loads((root / "config/arm_poses.json").read_text(encoding="utf-8"))
        for key, uv in refs.items():
            arm, name = key.split("/")
            self.assertEqual([after[arm][name]["camera_ref"]["u"], after[arm][name]["camera_ref"]["v"]], uv)
            self.assertEqual(after[arm][name]["pose"], before[arm][name]["pose"])
            self.assertEqual(after[arm][name]["camera_ref"]["tol_px"], before[arm][name]["camera_ref"]["tol_px"])

    def test_fix_needs_yes(self):
        with tempfile.TemporaryDirectory() as d:
            root = make_root(d)
            before = {p: (root / p).read_bytes() for p in CONFIGS}
            state = {"camera": {"A": SHIFT_UP, "status": "warn", "ref_sha": "abc"},
                     "base_values": lc.read_values(root), "ref_mode": "given"}
            lines = []
            rc = lc.run_fix(state, root=root, only=("roi", "center"), apply=True, confirm=lambda q: False,
                            out=lines.append, backup_root=Path(d) / "bak", ref_path=Path(d) / "light_ref.json",
                            ledger_path=Path(d) / "ledger.json")
            after = {p: (root / p).read_bytes() for p in before}
        self.assertEqual(before, after)
        self.assertNotEqual(rc, 0)
        self.assertTrue(any("쓰지 않았다" in s for s in lines))

    def test_propose_clamps_into_screen(self):
        base = {"obj_roi": {"camera-obj.py": [105, 110, 118, 126], "camera-color.py": [105, 110, 118, 126]},
                "center": [165.0, 178.0], "view_enter": 235.0, "view_exit": 110.0, "camera_refs": {}}
        new = lc.propose(np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 9.0]]), base)
        x, y, w, h = new["obj_roi"]["camera-obj.py"]
        self.assertLessEqual(y + h, 240)
        self.assertEqual(new["view_enter"], float(y + h - 1))       # 영역 아래 끝에 붙어 있다(239를 넘지 않는다)
        self.assertLessEqual(new["view_enter"], 239.0)

    def test_propose_scale(self):
        """카메라 높이가 바뀌어 화면 크기가 달라지면 ROI 크기와 px_per_mm도 그 비로 고친다."""
        base = {"obj_roi": {"camera-obj.py": [95, 152, 182, 83], "camera-color.py": [95, 152, 182, 83]},
                "center": [199.0, 193.0], "px_per_mm": -1.28, "view_enter": 234.0, "view_exit": 152.0,
                "camera_refs": {"arm2/pick_cyl": [198, 192]}}
        A = cv2.getRotationMatrix2D((160.0, 120.0), 0.0, 0.9)
        new = lc.propose(A, base)
        self.assertAlmostEqual(new["px_per_mm"], -1.152, places=3)
        self.assertEqual(new["obj_roi"]["camera-obj.py"][2:], [164, 75])
        same = lc.propose(np.array([[1.0, 0, 0], [0, 1.0, -3.0]]), base)
        self.assertEqual(same["px_per_mm"], -1.28)                   # 크기가 그대로면 건드리지 않는다


class SnapScriptTest(unittest.TestCase):
    def test_snap_script_is_setup_plus_frames(self):
        """--snap이 올릴 글: camera-obj.py 설정 부분에 장 수와 그림 없는 보내기를 붙인 것(파이썬 문법으로 읽힌다)."""
        text = lc.snap_script(7)
        compile(text, "snap", "exec")
        self.assertIn("FRAMES = 7", text)
        self.assertNotIn("while True", text)
        self.assertNotIn("draw_", text.split("FRAMES = 7")[1])
        self.assertIn("LCDONE", text)


class FixSafetyTest(unittest.TestCase):
    """검토(2026-12-14)에서 찾은 것: 두 번 옮기기, 그사이 고친 값 덮기, 일부만 옮긴 뒤 이동 잃기."""

    def stored(self, d, root):
        refp = Path(d) / "light_ref.json"
        refp.write_text(json.dumps({"camera": {"made": "M0", "values": lc.read_values(root)}}), encoding="utf-8")
        state = {"camera": {"A": SHIFT_UP, "status": "warn", "ref_made": "M0", "ref": "기준"},
                 "base_values": lc.read_values(root), "ref_mode": "stored"}
        return refp, state

    def fix(self, state, root, d, refp, **kw):
        lines = []
        kw.setdefault("confirm", lambda q: True)
        rc = lc.run_fix(state, root=root, out=lines.append, backup_root=Path(d) / "bak", ref_path=refp,
                        ledger_path=Path(d) / "ledger.json", **kw)
        return rc, lines

    def test_skips_values_changed_since_ref(self):
        with tempfile.TemporaryDirectory() as d:
            root = make_root(d)
            refp, state = self.stored(d, root)
            v = lc.read_values(root)
            key = sorted(v["camera_refs"])[0]
            v2 = copy_values(v)
            v2["camera_refs"][key] = [210, 170]                       # 기준을 잡은 뒤 다시 가르쳤다
            lc.write_values(v2, root, Path(d) / "b0")
            rc, lines = self.fix(state, root, d, refp, apply=True)
            after = lc.read_values(root)
        self.assertEqual(rc, 0)
        self.assertEqual(after["camera_refs"][key], [210, 170])
        self.assertEqual(after["center"][1], round(v["center"][1] - 4.4, 1))
        self.assertTrue(any("그사이 고침" in s for s in lines))

    def test_second_fix_moves_nothing(self):
        with tempfile.TemporaryDirectory() as d:
            root = make_root(d)
            refp, state = self.stored(d, root)
            self.fix(copy_values(state), root, d, refp, apply=True)
            once = {p: (root / p).read_bytes() for p in CONFIGS}
            rc, lines = self.fix(copy_values(state), root, d, refp, apply=True)
            twice = {p: (root / p).read_bytes() for p in CONFIGS}
        self.assertEqual(once, twice)
        self.assertTrue(any("옮길 값이 없다" in s for s in lines))

    def test_partial_fix_keeps_ref_and_rest_can_follow(self):
        with tempfile.TemporaryDirectory() as d:
            root = make_root(d)
            refp, state = self.stored(d, root)
            c0 = lc.read_values(root)["center"]
            rc, lines = self.fix(copy_values(state), root, d, refp, only=("roi",), apply=True)
            self.assertTrue(any("기준은 그대로" in s for s in lines))
            self.assertEqual(json.loads(refp.read_text(encoding="utf-8"))["camera"]["made"], "M0")
            rc, lines = self.fix(copy_values(state), root, d, refp, only=("center",), apply=True)
            c1 = lc.read_values(root)["center"]
        self.assertEqual(rc, 0)
        self.assertEqual(c1[1], round(c0[1] - 4.4, 1))

    def test_stops_if_file_changes_while_asking(self):
        with tempfile.TemporaryDirectory() as d:
            root = make_root(d)
            refp, state = self.stored(d, root)
            yaml = root / "config/line.yaml"

            def someone_edits(q):
                yaml.write_text(yaml.read_text(encoding="utf-8").replace("center_x: ", "center_x: 1", 1), encoding="utf-8")
                return True
            edited = None
            with self.assertRaises(SystemExit):
                self.fix(state, root, d, refp, apply=True, confirm=someone_edits)
            edited = yaml.read_text(encoding="utf-8")
            cam = (root / "config/camera.json").read_bytes() == (ROOT / "config/camera.json").read_bytes()
        self.assertIn("center_x: 1", edited)
        self.assertTrue(cam)

    def test_given_ref_needs_only_and_runs_once(self):
        with tempfile.TemporaryDirectory() as d:
            root = make_root(d)
            state = {"camera": {"A": SHIFT_UP, "status": "warn", "ref_sha": "abc", "ref": "옛.png"},
                     "base_values": lc.read_values(root), "ref_mode": "given"}
            refp = Path(d) / "light_ref.json"
            rc, lines = self.fix(copy_values(state), root, d, refp, apply=True)
            self.assertEqual(rc, 2)
            self.assertTrue(any("--only" in s for s in lines))
            rc, _ = self.fix(copy_values(state), root, d, refp, only=("roi", "center"), apply=True)
            self.assertEqual(rc, 0)
            state2 = dict(copy_values(state), base_values=lc.read_values(root))   # 같은 --ref로 다시 check한 것
            rc, lines = self.fix(state2, root, d, refp, only=("center",), apply=True)
        self.assertEqual(rc, 2)
        self.assertTrue(any("이미" in s for s in lines))

    def test_redo_asks_twice(self):
        with tempfile.TemporaryDirectory() as d:
            root = make_root(d)
            refp, state = self.stored(d, root)
            state["camera"]["status"] = "redo"
            asked = []
            rc, lines = self.fix(state, root, d, refp, apply=True, confirm=lambda q: asked.append(q) or False)
        self.assertEqual(rc, 1)
        self.assertIn("다시 맞춰야 함", asked[0])


def copy_values(v):
    return json.loads(json.dumps(v))


class StateTest(unittest.TestCase):
    def test_check_writes_state(self):
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            ref_png, cur_png = d / "ref.png", d / "cur.png"
            base = synth_rgb(7)
            cv2.imwrite(str(ref_png), cv2.cvtColor(base, cv2.COLOR_RGB2BGR))
            cv2.imwrite(str(cur_png), cv2.cvtColor(warp(base, similarity_matrix(0, -3.0, 0)), cv2.COLOR_RGB2BGR))
            (d / "r").mkdir()
            res = lc.run_check(cur_png, ref_override=ref_png, part_type="M1", state_path=d / "state.json",
                               picture_dir=d, out=lambda s: None, root=make_root(d / "r"))
            state = json.loads((d / "state.json").read_text(encoding="utf-8"))
        self.assertEqual(res["camera"]["status"], "warn")
        self.assertAlmostEqual(state["camera"]["dy_px"], -3.0, delta=0.5)
        self.assertEqual(state["light"]["status"], "unknown")      # 사진 한 장이라 조명은 보지 않는다
        self.assertIn("base_values", state)


class LightTest(unittest.TestCase):
    def test_health_without_ref_is_unknown(self):
        """판정 모델에 기준 화면 값이 없으면 health_check가 ok를 내도 조명은 모름이다."""
        import sys
        import types
        fake = types.SimpleNamespace(
            health_for=lambda frames, model, t: ({"status": "ok", "why": ["모델에 기준 화면 값이 없다"]}, None),
            load_model=lambda *a: {}, read_any=lambda f: [("M1#0", [{}] * 24)])
        real = sys.modules.get("cylinder_ad")
        sys.modules["cylinder_ad"] = fake
        try:
            r = lc.light_health("x", "M1")
        finally:
            if real is None:
                del sys.modules["cylinder_ad"]
            else:
                sys.modules["cylinder_ad"] = real
        self.assertEqual(r["status"], "unknown")

    def test_spread_warns_when_landmarks_on_one_side(self):
        rng = np.random.default_rng(0)
        P = np.array([[62 + 6 * i, 30 + 5 * (i % 3)] for i in range(7)], float)
        Q = P + [0.0, -3.0] + rng.normal(0, 0.3, P.shape)
        A = lc.fit_similarity(P, Q)
        motion = {"A": A, "rot_deg": 0.0, "scale": 1.0, "matched": 7,
                  "pairs": [(p[0], p[1], q[0], q[1]) for p, q in zip(P, Q)]}
        v = lc.camera_verdict(motion, 7)
        self.assertGreater(v["spread_px"], lc.SPREAD_WARN)
        self.assertTrue(any("몰려" in w for w in v["why"]))

    def test_notices_when_light_changed(self):
        same = {"turns": [{"turn": "M1#0", "tilt_deg": 0.5, "band_px": 0.3, "bright_ratio": 1.0}], "similarity": 0.95}
        moved = {"turns": [{"turn": "M1#0", "tilt_deg": -3.1, "band_px": 0.4, "bright_ratio": 0.85}], "similarity": 0.8}
        self.assertEqual(lc.light_notices(same), [])
        n = lc.light_notices(moved)
        self.assertEqual(len(n), 2)
        self.assertIn("기울기", n[0])
        self.assertIn("밝기", n[0])

    def test_light_unknown_without_model(self):
        r = lc.light_health(ROOT / "nothing-here", "M1", model_path=Path("/nonexistent/model.pt"))
        self.assertEqual(r["status"], "unknown")
        self.assertTrue(r["why"])

    @unittest.skipUnless(NEW_M1.exists() and OLD_M1.exists(), "새·옛 조명 사진이 없다")
    def test_band_similarity_old_vs_new(self):
        cam = OLD_BOARD if OLD_BOARD in json.loads((ROOT / "config/cylinder.json").read_text(encoding="utf-8")) else "cam1"
        ref = lc.band_ref(NEW_M1, turn=0, camera=cam)
        same = lc.band_compare(ref, lc.band_ref(NEW_M1, turn=1, camera=cam))
        other = lc.band_compare(ref, lc.band_ref(OLD_M1, turn=0, camera=cam))
        self.assertGreaterEqual(same["similarity"], lc.SIM_NOTICE)     # 같은 조명 두 바퀴: 0.93 넘음
        self.assertLess(other["similarity"], lc.SIM_NOTICE)            # 옛 조명: 0.80


@unittest.skipUnless(SNAP_1210.exists() and SNAP_1214.exists(), "스냅이 없다")
class RealSnapTest(unittest.TestCase):
    def test_snaps_1210_to_1214(self):
        """12-10 스냅 → 12-14 스냅: 벨트 가운데에서 위로 약 4.4 px(두 스냅을 손으로 맞대 본 값과 같다)."""
        ref = lc.load_scene(SNAP_1210)
        cur = lc.load_scene(SNAP_1214)
        pts = lc.pick_landmarks(ref)
        motion = lc.fit_motion(lc.match_landmarks(ref.rgb, cur.rgb, pts))
        v = lc.camera_verdict(motion, len(pts))
        self.assertEqual(v["status"], "warn")
        self.assertAlmostEqual(v["dx_px"], -0.3, delta=1.0)
        self.assertAlmostEqual(v["dy_px"], -4.4, delta=1.0)
        self.assertGreaterEqual(v["matched"], 8)


if __name__ == "__main__":
    unittest.main()
