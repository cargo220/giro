import argparse
import json
import tempfile
import time
import unittest
from pathlib import Path

import capture_dataset as cd
import conveyor


class FakeBelt:
    """move(mm), moving, position만 흉내 낸다. 테스트가 finish()로 이동을 끝낸다."""

    def __init__(self, state="Idle"):
        self.state = state
        self.position = 0.0
        self.moves = []
        self.moving = False
        self.closed = False

    def move(self, mm):
        if self.state in ("Alarm", "Hold", "Home"):
            return self.state.lower()
        self.moves.append(mm)
        self.moving = True
        return "ok"

    def finish(self):
        self.position += self.moves[-1]
        self.moving = False

    def close(self):
        self.closed = True


class Quiet:
    def __init__(self):
        self.said = []

    def say(self, msg):
        self.said.append(msg)


def make_args(**kw):
    base = dict(part="M001", kind="none", depth=None, width=None, length=None, angle=None, note="",
                auto=0.0, exposure=[7500], camera="cam1", belt_mm=None, angle_step=15.0)
    base.update(kw)
    return argparse.Namespace(**base)


def frame(seq, t):
    w, h = 4, 2
    return {"seq": seq, "width": w, "height": h, "exposure_us": 7500, "gain_db": 24.0, "t": t,
            "samples": [], "raw": bytes(w * h * 2)}


class TurnerTest(unittest.TestCase):
    def test_steps_and_full_turn(self):
        belt = FakeBelt()
        t = cd.Turner(belt, 15.0, -4.71, settle=0.5, feed_mm_min=900)
        self.assertEqual(t.shots, 24)
        t.start(100.0)
        self.assertEqual(t.poll(100.0), "ready")       # 첫 칸은 바로 찍는다
        t.taking()
        self.assertEqual(t.poll(100.1), "wait")        # 찍는 동안은 다시 알리지 않는다
        moved, msg = t.shot_done(100.2)
        self.assertTrue(moved)
        self.assertEqual(belt.moves, [-4.71])
        self.assertEqual(t.poll(100.3), "wait")        # 벨트가 도는 중
        belt.finish()
        self.assertEqual(t.poll(100.4), "wait")        # 섰지만 settle 동안 기다린다
        self.assertEqual(t.poll(100.95), "ready")
        for i in range(2, 24):
            t.taking()
            t.shot_done(200.0 + i)
            belt.finish()
            t.poll(200.0 + i)
        t.taking()
        moved, msg = t.shot_done(300.0)                # 24번째 칸
        self.assertFalse(moved)
        self.assertIn("24칸", msg)
        self.assertFalse(t.on)
        self.assertEqual(len(belt.moves), 23)          # 마지막 칸 뒤에는 옮기지 않는다

    def test_belt_refuses(self):
        belt = FakeBelt(state="Hold")
        t = cd.Turner(belt, 15.0, -4.71, settle=0.5, feed_mm_min=900)
        t.start(0.0)
        t.taking()
        moved, msg = t.shot_done(0.1)
        self.assertFalse(moved)
        self.assertIn("일시 정지", msg)
        self.assertFalse(t.on)

    def test_timeout(self):
        belt = FakeBelt()
        t = cd.Turner(belt, 15.0, -4.71, settle=0.5, feed_mm_min=900)
        t.start(0.0)
        t.taking()
        t.shot_done(0.0)
        self.assertEqual(t.poll(1.0), "wait")
        self.assertEqual(t.poll(cd.BELT_TIMEOUT + 10.0), "timeout")
        self.assertFalse(t.on)


class CaptureTurnTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.saved_frames = cd.FRAMES
        cd.FRAMES = Path(self.tmp.name)

    def tearDown(self):
        cd.FRAMES = self.saved_frames
        self.tmp.cleanup()

    def test_turn_saves_angle_and_belt(self):
        term = Quiet()
        cap = cd.Capture(make_args(), term, {"board": "test"}, [0.0, 0.0, 0.0], None)
        belt = FakeBelt()
        cap.turner = cd.Turner(belt, 15.0, -4.71, settle=0.0, feed_mm_min=900)
        cap.auto = True
        cap.toggle_turn(time.time())
        self.assertFalse(cap.auto)                      # 회전 촬영은 자동 저장을 끈다
        self.assertEqual(cap.label["angle_deg"], 0.0)
        seq = 0
        for _ in range(3):
            cap.turn_tick(time.time())
            self.assertIsNotNone(cap.pending)
            seq += 1
            cap.on_frame(frame(seq, time.time() + 1.0))
            self.assertIsNone(cap.pending)
            belt.finish()
        cap.turn_tick(time.time())
        files = sorted(cd.FRAMES.glob("M001/*.json"))
        self.assertEqual(len(files), 3)
        records = [json.loads(p.read_text(encoding="utf-8")) for p in files]
        self.assertEqual([r["label"]["angle_deg"] for r in records], [0.0, 15.0, 30.0])
        self.assertEqual([r["belt_mm"] for r in records], [0.0, -4.71, -9.42])
        self.assertIn("_a15_", files[1].name)
        self.assertEqual(cap.turner.taken, 3)

    def test_dent_without_values_does_not_start(self):
        term = Quiet()
        cap = cd.Capture(make_args(kind="dent"), term, {}, [0.0, 0.0, 0.0], None)
        cap.turner = cd.Turner(FakeBelt(), 15.0, -4.71, settle=0.0, feed_mm_min=900)
        cap.toggle_turn(time.time())
        self.assertFalse(cap.turner.on)
        self.assertIn("깊이", term.said[-1])

    def test_without_turn_option(self):
        term = Quiet()
        cap = cd.Capture(make_args(), term, {}, [0.0, 0.0, 0.0], None)
        cap.on_key("t")
        self.assertIn("--turn", term.said[-1])


class OpenTurnerTest(unittest.TestCase):
    def test_alarm_belt_is_closed(self):
        belt = FakeBelt(state="Alarm")
        saved = conveyor.open_belt
        conveyor.open_belt = lambda mode, port: belt
        try:
            turner, msg = cd.open_turner(argparse.Namespace(turn=15.0, belt="ctrl2", settle=0.5))
        finally:
            conveyor.open_belt = saved
        self.assertIsNone(turner)
        self.assertIn("원점 복귀 전", msg)
        self.assertTrue(belt.closed)

    def test_step_from_roller_geometry(self):
        belt = FakeBelt()
        saved = conveyor.open_belt
        conveyor.open_belt = lambda mode, port: belt
        try:
            turner, msg = cd.open_turner(argparse.Namespace(turn=15.0, belt="ctrl2", settle=0.5))
        finally:
            conveyor.open_belt = saved
        import roller_kinematics as rk
        expect = rk.belt_for_cylinder(rk.Geometry.from_dict(rk.load()), 15.0)
        self.assertAlmostEqual(turner.belt_mm, expect)
        self.assertEqual(turner.shots, 24)
        self.assertIn("24칸", msg)


if __name__ == "__main__":
    unittest.main()
