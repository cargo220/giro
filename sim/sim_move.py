#!/usr/bin/env python3
# 시뮬레이션의 팔을 관절 각도로 움직인다. Gazebo(sim/launch/giro_sim.launch.py)가 떠 있어야 한다.
#
#   python3 sim/sim_move.py arm1 0 20 -20 0 -60 0          # 관절 1~6 각도(°)로 2초에 걸쳐 간다
#   python3 sim/sim_move.py arm2 30 0 0 0 0 0 --sec 4
#   python3 sim/sim_move.py home                           # 두 팔을 모두 0으로
#   python3 sim/sim_move.py demo                           # 두 팔이 번갈아 벨트 위로 뻗었다 돌아온다
#
# 각도는 Mirobot 관절 한계 안으로 자른다. 한계는 WLKATA 공식 URDF 값이다.
# 궤적은 /<팔>_controller/joint_trajectory로 보낸다. 다 갈 때까지 기다리지 않고 보내고 끝낸다(demo는 기다린다).

import argparse
import math
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARMS = ("arm1", "arm2")
# 관절 한계(°). sim/urdf/mirobot.xacro와 같다.
LIMITS = ((-110, 160), (-35, 70), (-120, 60), (-180, 145), (-200, 30), (-360, 360))
# 벨트 위로 뻗은 자세(°). 팔 정면이 벨트를 보게 놓았다는 전제다.
REACH = (0, 35, -15, 0, -70, 0)


def clamp(angles):
    out = []
    for a, (lo, hi) in zip(angles, LIMITS):
        if not lo <= a <= hi:
            print("관절 한계(%g~%g°) 밖이라 자른다: %g" % (lo, hi, a), file=sys.stderr)
        out.append(min(max(a, lo), hi))
    return out


class Mover(Node):
    def __init__(self):
        super().__init__("sim_move")
        self.pubs = {arm: self.create_publisher(JointTrajectory, "/%s_controller/joint_trajectory" % arm, 10)
                     for arm in ARMS}

    def send(self, arm, degrees, sec):
        msg = JointTrajectory()
        msg.joint_names = ["%s_joint%d" % (arm, i) for i in range(1, 7)]
        point = JointTrajectoryPoint()
        point.positions = [math.radians(a) for a in clamp(degrees)]
        whole = int(sec)
        point.time_from_start = Duration(sec=whole, nanosec=int((sec - whole) * 1e9))
        msg.points = [point]
        # 구독자가 붙기 전에 보내면 사라진다. 컨트롤러가 붙을 때까지 잠깐 기다린다.
        deadline = time.time() + 3.0
        while self.pubs[arm].get_subscription_count() == 0 and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.pubs[arm].get_subscription_count() == 0:
            print("%s_controller가 없다. 시뮬레이션이 떠 있는지 본다" % arm, file=sys.stderr)
            return False
        self.pubs[arm].publish(msg)
        print("보냄 %s → %s° (%.1f초)" % (arm, " ".join("%g" % a for a in clamp(degrees)), sec))
        return True


def main():
    ap = argparse.ArgumentParser(description="시뮬레이션 팔을 관절 각도로 움직인다")
    ap.add_argument("target", help="arm1, arm2, home, demo")
    ap.add_argument("angles", nargs="*", type=float, help="관절 1~6 각도(°). arm1·arm2일 때")
    ap.add_argument("--sec", type=float, default=2.0, help="가는 데 걸리는 시간")
    args = ap.parse_args()

    rclpy.init()
    node = Mover()
    try:
        if args.target in ARMS:
            if len(args.angles) != 6:
                print("관절 각도 여섯 개를 준다", file=sys.stderr)
                return 2
            return 0 if node.send(args.target, args.angles, args.sec) else 1
        if args.target == "home":
            ok = all(node.send(arm, [0] * 6, args.sec) for arm in ARMS)
            return 0 if ok else 1
        if args.target == "demo":
            for arm in ARMS:
                if not node.send(arm, REACH, args.sec):
                    return 1
                time.sleep(args.sec + 0.5)
                node.send(arm, [0] * 6, args.sec)
                time.sleep(args.sec + 0.5)
            return 0
        print("target은 arm1, arm2, home, demo 가운데 하나다", file=sys.stderr)
        return 2
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
