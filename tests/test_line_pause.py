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


if __name__ == "__main__":
    unittest.main()
