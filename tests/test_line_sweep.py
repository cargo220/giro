import json
import unittest

try:
    import rclpy
    HAVE_ROS = True
except ImportError:
    HAVE_ROS = False


@unittest.skipUnless(HAVE_ROS, "rclpy를 불러올 수 없다")
class SweepTest(unittest.TestCase):
    """line2 패널 불량 사진: 정렬이 끝나면 벨트를 앞뒤로 움직여 링 반사 띠가 패널 전체를 지나가게 한 뒤 다시 정렬해 선다.
    움직일 거리(한쪽) = (패널 길이 px + 띠 폭 px) / |px/mm| / 2 + 여유, 상한 sweep_max_mm."""

    def setUp(self):
        import line_controller_node as lc
        self.lc = lc
        rclpy.init()
        n = self.node = lc.LineController()
        n.axis, n.px_per_mm, n.camera_dir = "x", -1.3667, 1
        n.center = (220.0, 122.0)
        n.roller_inspect = False
        n.sweep_inspect, n.sweep_ring_px, n.sweep_len_px = True, 30.0, 80.0
        n.sweep_margin_mm, n.sweep_max_mm, n.sweep_speed = 5.0, 50.0, 20
        n.belt_moving, n.belt_d, n.last_blocks = False, 100.0, 0.0
        self.speeds, self.moves, self.insp = [], [], []
        n.move_pub.publish = lambda msg: self.moves.append(msg.data)
        n.inspect_pub.publish = lambda msg: self.insp.append(json.loads(msg.data))

        def send_speed(v):
            self.speeds.append(v)
            n.want_speed = v
        n.send_speed = send_speed

    def tearDown(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def panel(self, t, ext=(190.0, 250.0), x=220.0):
        n = self.node
        n.last_blocks = t
        n.match([("RED", x, 122.0, ext)], t)

    def half(self, length):
        return (length + 30.0) / 1.3667 / 2 + 5.0

    def test_sweep_then_align_then_hold(self):
        n = self.node
        self.panel(10.0)
        n.state = "align"
        n.aligned()
        self.assertEqual(n.state, "sweep")
        h = self.half(60.0)                                    # 둘레 190~250 → 길이 60 px
        self.assertAlmostEqual(n.sweep["half_mm"], h, places=3)
        self.assertEqual([round(d, 2) for d in n.sweep["legs"]], [round(100 - h, 2), round(100 + h, 2), 100.0])
        self.assertEqual(self.speeds[-1], -20)                 # 처음에는 공급 반대쪽(들어오는 쪽)으로
        n.belt_d = 100 - h + 0.5
        n.step_sweep(11.0)
        self.assertEqual(n.sweep["i"], 0)                      # 아직 못 닿음
        n.belt_d = 100 - h - 0.2
        n.step_sweep(12.0)
        self.assertEqual((n.sweep["i"], self.speeds[-1]), (1, 20))
        n.belt_d = 100 + h + 0.1
        n.step_sweep(15.0)
        self.assertEqual((n.sweep["i"], self.speeds[-1]), (2, -20))
        n.belt_d = 99.9
        n.step_sweep(18.0)
        self.assertEqual(self.speeds[-1], 0)
        self.assertEqual(n.state, "align")                     # 처음 자리로 돌아와 다시 맞춘다
        self.assertTrue(n.swept)
        n.aligned()
        self.assertEqual(n.state, "hold")                      # 이 부품은 이미 찍었다

    def test_back_leg_stops_at_edge_limit(self):
        # 2026-12-16 Lee: 처음 되돌아갈 때 패널이 벨트 끝을 넘어갔다. 되돌아가는 쪽 패널 끝이 화면 경계(sweep_back_edge_px)를
        # 넘지 않게 그쪽 거리만 줄인다. 반대쪽 거리는 그대로다
        n = self.node
        n.sweep_back_edge_px = 305.0
        self.panel(10.0, ext=(170.0, 273.0))                   # 길이 103 px: 한쪽 50 mm(상한)이면 끝이 341 px까지 간다
        n.state = "align"
        n.aligned()
        back = (305.0 - 273.0) / 1.3667                        # 23.4 mm
        self.assertAlmostEqual(n.sweep["back_mm"], back, places=2)
        self.assertEqual([round(d, 1) for d in n.sweep["legs"]], [round(100 - back, 1), 150.0, 100.0])
        # 가는 중에도 본다: 카메라가 패널 끝을 경계 밖에서 보면 그 구간을 바로 끝낸다
        n.belt_d = 100 - 5.0
        self.panel(11.0, ext=(205.0, 308.0), x=256.0)
        n.step_sweep(11.0)
        self.assertEqual((n.sweep["i"], self.speeds[-1]), (1, 20))

    def test_back_limit_off_or_far(self):
        n = self.node
        self.panel(10.0)                                       # 190~250, 한쪽 37.9 mm → 끝 302 px
        n.sweep_back_edge_px = 305.0
        n.state = "align"
        n.aligned()
        self.assertAlmostEqual(n.sweep["back_mm"], self.half(60.0), places=3)   # 경계 안이면 줄이지 않는다
        n.sweep, n.swept, n.sweep_back_edge_px = None, False, 0.0              # 0이면 쓰지 않는다
        self.panel(20.0, ext=(170.0, 273.0))
        n.state = "align"
        n.aligned()
        self.assertAlmostEqual(n.sweep["back_mm"], 50.0, places=3)

    def test_distance_cap_and_unknown_length(self):
        n = self.node
        self.panel(10.0, ext=(130.0, 310.0))                   # 길이 180 px → 한쪽 81.8 mm라 상한 50
        n.aligned()
        self.assertAlmostEqual(n.sweep["half_mm"], 50.0)
        n.enter("manual")
        n.tracks = {}
        self.panel(20.0, ext=None)                             # 둘레를 모르면 sweep_len_px 80으로 잰다
        n.aligned()
        self.assertAlmostEqual(n.sweep["half_mm"], self.half(80.0), places=3)

    def test_inspect_status_for_recorder(self):
        n = self.node
        self.panel(10.0)
        n.aligned()
        n.report(force=True)
        self.assertEqual({k: self.insp[-1][k] for k in ("active", "done", "run", "kind")},
                         {"active": True, "done": False, "run": 1, "kind": "sweep"})
        for d in (0.0, 200.0, 99.0):                          # 세 구간을 다 지나간다
            n.belt_d = d
            n.step_sweep(20.0)
        n.report(force=True)
        self.assertTrue(self.insp[-1]["done"])                  # 사진 도구가 이 폴더를 닫는다
        # 세운 부품을 팔이 집어 가면 다음 부품은 새 번호로 다시 찍는다
        n.state, n.hold_ids, n.tracks = "hold", set(), {}
        n.step_hold(30.0)
        n.step_hold(31.5)
        self.assertFalse(n.swept)
        n.report(force=True)
        self.assertFalse(self.insp[-1]["active"])
        self.panel(40.0)
        n.aligned()
        self.assertEqual(n.sweep["run"], 2)

    def test_stuck_belt_gives_up(self):
        n = self.node
        self.panel(10.0)
        n.aligned()
        t0 = n.sweep["leg_t0"]
        n.step_sweep(t0 + n.sweep["leg_limit"] - 0.5)
        self.assertEqual(n.state, "sweep")
        n.step_sweep(t0 + n.sweep["leg_limit"] + 0.5)          # 벨트가 안 움직인다
        self.assertEqual(self.speeds[-1], 0)
        self.assertEqual(n.state, "align")                     # 다시 맞춰 서고, 같은 부품을 또 돌지 않는다
        self.assertTrue(n.swept)

    def test_resume_after_pause_keeps_leg(self):
        n = self.node
        self.panel(10.0)
        n.aligned()
        n.belt_d = 50.0
        n.step_sweep(11.0)                                     # 첫 구간을 지나 둘째(앞으로) 구간
        legs = list(n.sweep["legs"])
        n.enter("sweep")                                       # 팔 작업·카메라 끊김 뒤 하던 일을 잇는다
        self.assertEqual(n.sweep["legs"], legs)
        self.assertEqual((n.sweep["i"], self.speeds[-1]), (1, 20))

    def test_off_goes_straight_to_hold(self):
        n = self.node
        n.sweep_inspect = False
        self.panel(10.0)
        n.aligned()
        self.assertEqual(n.state, "hold")


if __name__ == "__main__":
    unittest.main()
