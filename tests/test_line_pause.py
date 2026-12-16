import unittest

try:
    import rclpy
    HAVE_ROS = True
except ImportError:
    HAVE_ROS = False


@unittest.skipUnless(HAVE_ROS, "rclpy를 불러올 수 없다")
class ArmPauseTest(unittest.TestCase):
    """팔이 라인 앞에서 일하는 동안(line/arm_busy) 자동 라인이 벨트를 세우고 판단을 미루는지."""

    def setUp(self):
        import line_controller_node as lc
        rclpy.init()
        self.node = lc.LineController()
        self.sent = []

        def send_speed(value):
            self.sent.append(value)
            self.node.want_speed = value
        self.node.send_speed = send_speed

    def tearDown(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def test_feed_pauses_and_resumes(self):
        n = self.node
        n.state, n.want_speed, n.feed_since = "feed", 30, 0.0
        n.arm_busy, n.arm_busy_at = True, 100.0
        self.assertTrue(n.arm_pause(100.0))
        self.assertTrue(n.paused)
        self.assertEqual(self.sent, [0])                       # 공급 중이던 벨트를 세운다
        self.assertTrue(n.arm_pause(100.5))
        self.assertEqual(self.sent, [0])                       # 작업 중에는 더 보내지 않는다
        n.tracks = {7: object()}                               # 팔이 들고 간 부품이 남긴 추적
        n.arm_busy, n.arm_busy_at = False, 101.0
        self.assertTrue(n.arm_pause(101.0))                    # 막 끝났다: arm_clear_sec 기다린다
        self.assertTrue(n.arm_pause(101.0 + n.arm_clear_sec - 0.1))
        self.assertFalse(n.arm_pause(101.0 + n.arm_clear_sec + 0.1))
        self.assertFalse(n.paused)
        self.assertEqual(n.tracks, {})                         # 남은 추적을 버리고 새로 본다
        self.assertEqual(self.sent[-1], n.camera_dir * n.feed_speed)   # 하던 공급을 잇는다

    def test_hold_does_not_send_belt(self):
        n = self.node
        n.state, n.want_speed = "hold", 0
        n.arm_busy, n.arm_busy_at = True, 100.0
        self.assertTrue(n.arm_pause(100.0))
        self.assertEqual(self.sent, [])                        # 이미 서 있으면 보낼 것이 없다

    def test_stale_signal_is_ignored(self):
        n = self.node
        n.state = "hold"
        n.arm_busy, n.arm_busy_at = True, 100.0
        self.assertFalse(n.arm_pause(100.0 + n.arm_busy_fresh_sec + 0.5))   # 셀 노드가 꺼져 신호가 끊김
        self.assertFalse(n.paused)


@unittest.skipUnless(HAVE_ROS, "rclpy를 불러올 수 없다")
class AlignPrecisionTest(unittest.TestCase):
    """정렬은 선 뒤 여러 장의 가운데값으로 재고, 앞선 이동에서 실제로 움직인 px로 px/mm를 고친다."""

    def setUp(self):
        import line_controller_node as lc
        self.lc = lc
        rclpy.init()
        n = self.node = lc.LineController()
        n.axis, n.px_per_mm, n.camera_dir = "y", -1.28, 1
        n.center = (199.0, 165.0)
        n.tolerance_px, n.settle_sec, n.align_samples, n.align_sample_sec = 1.0, 0.6, 6, 1.5
        n.belt_moving, n.belt_d = False, 0.0
        self.moves = []
        n.move_pub.publish = lambda msg: self.moves.append(msg.data)
        n.send_speed = lambda v: setattr(n, "want_speed", v)
        n.enter("align")

    def tearDown(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def see(self, t0, vs, d):
        """벨트 D가 d에 선 채로 t0부터 0.04초 간격으로 v값들을 본다."""
        n = self.node
        n.belt_d = d
        for k, v in enumerate(vs):
            t = t0 + k * 0.04
            n.last_blocks = t
            n.match([("OBJ", 199.0, float(v))], t)

    def test_median_and_gain(self):
        n = self.node
        n.align_wait_since = 100.0
        # 원기둥이 v 195에 섰다(목표 165, 30 px 남음). 한 장은 튀어도(203) 가운데값 195를 쓴다
        self.see(100.7, [195, 194, 196, 203, 195, 195], 0.0)
        n.step_align(100.95)
        self.assertEqual(len(self.moves), 1)
        self.assertAlmostEqual(self.moves[0], 30 / 1.28, places=3)
        # 벨트가 미끄러져 23.4 mm에 24 px만 움직였다(1.03 px/mm). 6 px 남은 것을 그 비율로 옮긴다
        n.align_wait_since = 102.0
        self.see(102.7, [171, 171, 171, 171, 170, 171], 23.44)
        n.step_align(102.95)
        self.assertEqual(len(self.moves), 2)
        self.assertAlmostEqual(self.moves[1], 6 / (24 / (30 / 1.28)), places=2)
        self.assertEqual(n.state, "align")
        # 1 px 안에 들어오면 hold
        n.align_wait_since = 104.0
        self.see(104.7, [165, 166, 165, 165, 164, 165], 29.3)
        n.step_align(104.95)
        self.assertEqual(n.state, "hold")
        self.assertEqual(len(self.moves), 2)

    def test_waits_for_samples_after_settle(self):
        n = self.node
        n.align_wait_since = 100.0
        self.see(100.3, [195, 195, 195], 0.0)          # 선 지 0.6초 전의 검출은 쓰지 않는다
        n.step_align(100.62)
        self.assertEqual(self.moves, [])
        self.see(100.65, [195, 195], 0.0)              # 2장뿐: 더 모은다
        n.step_align(100.75)
        self.assertEqual(self.moves, [])
        n.step_align(102.2)                            # 1.5초가 지나면 있는 만큼으로 잰다
        self.assertEqual(len(self.moves), 1)


@unittest.skipUnless(HAVE_ROS, "rclpy를 불러올 수 없다")
class FeedTimeoutTest(unittest.TestCase):
    """공급 중 부품이 안 보이면 feed_timeout_sec 뒤 자동을 끈다. 0이면 끄지 않는다(2026-12-16 line2: arm2가 패널을
    놓기 전에 30초가 지나 line2가 스스로 멈췄다)."""

    def setUp(self):
        import line_controller_node as lc
        rclpy.init()
        self.node = lc.LineController()

    def tearDown(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def test_timeout_and_off(self):
        n = self.node
        n.feed_since = 100.0
        n.feed_timeout_sec = 30.0
        self.assertFalse(n.feed_timed_out(129.0))
        self.assertTrue(n.feed_timed_out(131.0))
        n.feed_timeout_sec = 0.0
        self.assertFalse(n.feed_timed_out(100000.0))


@unittest.skipUnless(HAVE_ROS, "rclpy를 불러올 수 없다")
class CameraGapTest(unittest.TestCase):
    """카메라 /blocks 줄이 끊긴 동안 벨트를 세우고 기다렸다가, 다시 오면 하던 일을 잇는다(2026-12-10 cam1 센서 멈춤)."""

    def setUp(self):
        import line_controller_node as lc
        rclpy.init()
        n = self.node = lc.LineController()
        n.axis, n.px_per_mm, n.camera_dir = "y", -1.28, 1
        n.center = (199.0, 193.0)
        n.belt_d, n.belt_moving = 0.0, False
        self.sent = []

        def send_speed(value):
            self.sent.append(value)
            n.want_speed = value
        n.send_speed = send_speed

    def tearDown(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def test_feed_stops_while_camera_silent_and_resumes(self):
        n = self.node
        n.last_blocks = 100.0
        n.enter("feed")
        self.assertEqual(self.sent, [30])
        n.tracks = {3: object()}                                # 끊기기 전 추적(갱신도 안 지워짐)
        self.assertFalse(n.camera_wait(100.5))
        self.assertTrue(n.camera_wait(101.5))                   # 1초 넘게 안 옴: 세운다
        self.assertEqual(self.sent, [30, 0])
        self.assertTrue(n.camera_wait(105.0))
        self.assertEqual(self.sent, [30, 0])                    # 기다리는 동안 더 보내지 않는다
        n.last_blocks = 106.0                                   # 보드가 센서를 다시 켜고 줄이 다시 온다
        self.assertFalse(n.camera_wait(106.1))
        self.assertEqual(self.sent[-1], 30)                     # 하던 공급을 잇는다
        self.assertEqual(n.state, "feed")

    def test_hold_keeps_part_through_gap(self):
        n = self.node
        n.last_blocks, n.state, n.want_speed, n.hold_ids = 100.0, "hold", 0, {3}
        self.assertTrue(n.camera_wait(102.0))
        self.assertEqual(self.sent, [])                         # 이미 서 있다
        n.last_blocks = 107.0
        self.assertFalse(n.camera_wait(107.1))
        self.assertEqual((n.state, n.hold_ids), ("hold", {3}))  # 세운 부품을 놓쳤다고 보지 않는다

    def test_gives_up_after_long_gap(self):
        n = self.node
        n.last_blocks, n.state, n.want_speed = 100.0, "align", 0
        n.tracks = {3: object()}
        self.assertTrue(n.camera_wait(102.0))
        self.assertTrue(n.camera_wait(102.0 + n.camera_give_up_sec + 0.1))
        self.assertEqual((n.state, n.tracks), ("manual", {}))

    def test_auto_not_started_without_camera(self):
        n = self.node
        n.tracks = {3: object()}
        n.last_blocks = 0.0                                     # 카메라 줄이 한 번도 안 옴(또는 끊김)
        n.set_auto(True)
        self.assertEqual((n.state, n.tracks), ("manual", {}))   # 끊기기 전 추적으로 정렬을 고르지 않는다
        n.pending_auto = True
        n.set_auto(False)
        self.assertFalse(n.pending_auto)                        # 끄면 미뤄 둔 자동 켜기도 지운다



@unittest.skipUnless(HAVE_ROS, "rclpy를 불러올 수 없다")
class LeadAlignTest(unittest.TestCase):
    """다 보일 때까지 다가가기: 영역 끝에 걸린(일부만 보이는) 부품은 서지 않고, 다 들어오면 가운데를 193에 세운다.
    2026-12-10 끊어 움직임을 고치되 서는 자리(가운데 193)는 그대로 두어 가르친 집는 자세를 그대로 쓴다."""

    def setUp(self):
        import line_controller_node as lc
        rclpy.init()
        n = self.node = lc.LineController()
        n.axis, n.px_per_mm, n.camera_dir = "y", -1.28, 1          # 부품은 v가 작아지는 쪽(롤러 쪽)으로 간다
        n.center, n.align_on, n.approach_px = (199.0, 193.0), "lead", 12.0
        n.view_enter, n.view_exit = 234.0, 152.0
        n.belt_d = 0.0

    def tearDown(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def see(self, text):
        self.node.tracks = {}
        self.node.on_blocks(type("M", (), {"data": text})())

    def test_partial_part_keeps_feeding(self):
        n = self.node
        # H(세로 80)가 아래 끝(234)에 걸려 위 40 px만 보인다: 보이는 가운데 214는 202처럼 가까워도 믿지 않는다
        self.see("RED@198,203;w=69;h=60;bx=164;by=175")
        self.assertFalse(n.lead_in_zone())
        self.see("RED@198,194;w=69;h=78;bx=164;by=155")             # 155~232: 아래 끝에서 떨어져 다 들어왔다
        self.assertTrue(n.lead_in_zone())                            # 가운데가 12 px 안: 멈추고 가운데로 맞춘다
        self.assertEqual(n.target(), 193.0)                          # 서는 자리는 예전 그대로

    def test_cylinder_stops_when_fully_in(self):
        n = self.node
        self.see("BLUE@198,215;w=124;h=40;bx=136;by=195")           # 원기둥(세로 52)이 아래 끝에 걸림
        self.assertFalse(n.lead_in_zone())
        self.see("BLUE@198,204;w=124;h=52;bx=136;by=178")           # 178~229: 다 들어왔고 가운데 204
        self.assertTrue(n.lead_in_zone())

    def test_long_part_stops_near_exit(self):
        n = self.node
        self.see("RED@198,193;w=69;h=83;bx=164;by=153")             # 영역보다 길어 늘 아래 끝에 걸림
        self.assertTrue(n.lead_in_zone())                            # 앞 끝이 롤러 쪽 끝에 오면 선다

    def test_without_box_falls_back_to_center(self):
        n = self.node
        self.see("OBJ@198,215")
        self.assertFalse(n.lead_in_zone())
        self.see("OBJ@198,204")
        self.assertTrue(n.lead_in_zone())

    def test_center_mode_unchanged(self):
        n = self.node
        n.align_on = "center"
        self.see("RED@198,203;w=69;h=60;bx=164;by=175")
        self.assertTrue(n.lead_in_zone())                            # 예전 방식은 보이는 가운데로 선다
        self.assertEqual(n.group_value([180.0, 200.0]), 190.0)


@unittest.skipUnless(HAVE_ROS, "rclpy를 불러올 수 없다")
class RollerInspectTest(unittest.TestCase):
    """롤러 검사: 원기둥이 롤러에 있는 동안 벨트를 이어 돌리고, 막히면 뒤로 돌려 한 바퀴를 채운다(2026-12-10 Lee)."""

    def setUp(self):
        import tempfile
        from pathlib import Path
        import cell_state
        import line_controller_node as lc
        self.cs = cell_state
        self.tmp = tempfile.TemporaryDirectory()
        self.path = Path(self.tmp.name) / "cell_state.json"
        rclpy.init()
        n = self.node = lc.LineController()
        n.axis, n.px_per_mm, n.camera_dir, n.feed_speed = "y", -1.28, 1, 30
        n.roller_inspect, n.state_path, n.rev_mm, n.rev_margin_mm, n.reverse_max_mm = True, str(self.path), 113.1, 10.0, 160.0
        n.belt_d, n.last_blocks = 0.0, 1e12
        self.sent = []

        def send_speed(value):
            self.sent.append(value)
            n.want_speed = value
        n.send_speed = send_speed

    def tearDown(self):
        self.node.destroy_node()
        rclpy.shutdown()
        self.tmp.cleanup()

    def roller(self, full, now):
        self.cs.set_roller(full, "시험", self.path)
        self.node.roller_read_at = 0.0
        self.node.watch_roller(now)

    def test_counts_range_not_sum(self):
        n = self.node
        self.roller(True, 1.0)
        self.assertTrue(n.inspecting())
        for d in (50.0, 20.0, 0.0):                      # 앞으로 50 갔다가 뒤로 0까지: 범위 50
            n.belt_d = d
            n.track_inspection(2.0)
        self.assertEqual(n.insp["d_max"] - n.insp["d_min"], 50.0)
        n.belt_d = -74.0                                 # 뒤로 더 가서 범위 124 → 한 바퀴(113.1) + 여유(10) 넘음
        n.track_inspection(3.0)
        self.assertTrue(n.insp["done"])
        self.assertFalse(n.inspecting())
        self.roller(False, 4.0)
        self.assertIsNone(n.insp)

    def test_feed_keeps_rotating_while_inspecting(self):
        n = self.node
        self.roller(True, 1.0)
        n.enter("feed")
        n.feed_since = -100.0                            # 공급 시간 제한(30초)을 넘겼어도
        n.tick()
        self.assertEqual(n.state, "feed")                # 검사 중이면 이어 돈다
        n.insp["done"] = True
        n.feed_since = -100.0
        n.tick()
        self.assertEqual(n.state, "manual")              # 검사가 끝나면 원래대로 선다

    def test_reverse_until_one_turn(self):
        n = self.node
        self.roller(True, 1.0)
        n.belt_d = 40.0                                  # 앞으로 40 mm 돈 뒤 원기둥이 정렬 자리에 섰다
        n.track_inspection(1.5)
        n.state, n.hold_ids = "hold", {1}
        n.reverse_req = True
        n.tick()
        self.assertEqual(n.state, "reverse")
        self.assertEqual(self.sent[-1], -30)             # 뒤로(공급 반대)
        self.assertFalse(n.reverse_req)
        n.tracks = {1: object()}
        n.belt_d = -60.0                                 # 범위 100: 아직
        n.track_inspection(2.0)
        n.step_reverse(2.0)
        self.assertEqual(n.state, "reverse")
        n.belt_d = -84.0                                 # 범위 124: 다 봤다
        n.track_inspection(3.0)
        n.step_reverse(3.0)
        self.assertEqual(n.state, "feed")                # 다시 공급해 기다리던 원기둥을 가져온다
        self.assertEqual(self.sent[-2:], [0, 30])
        self.assertEqual(n.tracks, {})

    def test_reverse_limit(self):
        n = self.node
        self.roller(True, 1.0)
        n.state, n.hold_ids, n.reverse_req = "hold", {1}, True
        n.tick()
        n.belt_d = -161.0
        n.step_reverse(2.0)                              # 한도를 넘으면 검사 중이어도 멈추고 공급
        self.assertEqual(n.state, "feed")

    def photos(self, run, complete, gap=6.4, at=10.0):
        n = self.node
        n.photos = {"run": run, "dir": "/tmp/x", "frames": 40, "max_gap_deg": gap, "complete": complete, "open": True}
        n.photos_at = at

    def test_photo_check_waits_for_full_photos(self):
        n = self.node
        n.photo_check = True
        self.roller(True, 1.0)
        run = n.insp["run"]
        self.photos(run, False, gap=38.0)                # 카메라가 멈춰 사진에 38° 빈 곳
        n.belt_d = 124.0
        n.track_inspection(10.0)
        self.assertTrue(n.inspecting())                  # 벨트 거리는 채웠지만 더 돈다
        self.assertTrue(n.insp["photo_wait"])
        self.photos(run, True)
        n.belt_d = 140.0
        n.track_inspection(10.5)
        self.assertFalse(n.inspecting())

    def test_photo_check_other_run_and_limit(self):
        n = self.node
        n.photo_check = True
        self.roller(True, 1.0)
        self.photos(n.insp["run"] - 1, True)             # 앞 원기둥의 사진은 이 검사에 쓰지 않는다
        n.belt_d = 124.0
        n.track_inspection(10.0)
        self.assertTrue(n.inspecting())
        n.belt_d = 124.0 + 113.1                         # 한 바퀴 더 돌아도 못 채우면 끝내고 판정에 맡긴다
        n.track_inspection(10.0)
        self.assertFalse(n.inspecting())

    def test_photo_check_without_recorder(self):
        n = self.node
        n.photo_check = True
        self.roller(True, 1.0)
        self.photos(n.insp["run"], False, at=0.0)        # 사진 상태가 오래돼 사진 모으기가 없다고 본다
        n.belt_d = 124.0
        n.track_inspection(10.0)
        self.assertFalse(n.inspecting())                 # 예전처럼 벨트 거리로만 끝낸다

    def test_reinspect_starts_new_run(self):
        from std_msgs.msg import Bool
        n = self.node
        self.roller(True, 1.0)
        first = n.insp["run"]
        n.belt_d = 124.0
        n.track_inspection(2.0)
        self.assertFalse(n.inspecting())
        n.on_reinspect(Bool(data=True))                  # 판정이 모름: 한 바퀴 다시
        self.assertTrue(n.inspecting())
        self.assertEqual(n.insp["run"], first + 1)
        self.assertEqual(n.insp["d_max"] - n.insp["d_min"], 0.0)
        self.roller(False, 3.0)
        n.on_reinspect(Bool(data=True))                  # 롤러가 비었으면 무시한다
        self.assertIsNone(n.insp)

    def test_no_reverse_when_done(self):
        n = self.node
        self.roller(True, 1.0)
        n.insp["done"] = True
        n.state, n.hold_ids, n.reverse_req = "hold", {1}, True
        n.tracks = {1: type("T", (), {"id": 1, "color": "BLUE", "x": 198.0, "y": 181.0})()}
        n.tick()
        self.assertEqual(n.state, "hold")                # 다 봤으면 뒤로 돌 일이 없다


if __name__ == "__main__":
    unittest.main()
