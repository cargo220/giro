import unittest
from unittest import mock

import rclpy

import block_bridge_node as bb


class FakeCam:
    """보드 대신. read_stdout은 넣어 둔 글을 차례로 내준다. exec로 올린 글을 모은다."""

    def __init__(self):
        self.out = []
        self.execs = []
        self.stops = 0

    def stop(self):
        self.stops += 1

    def read_stdout(self):
        return self.out.pop(0) if self.out else ""

    def exec(self, text):
        self.execs.append(text)

    def streaming(self, on):
        pass

    def read_frame(self):
        return None

    def disconnect(self):
        pass


class BlockBridgeRestartTest(unittest.TestCase):
    """보드 스크립트가 죽으면(Traceback·REPL, BLOCKS가 오래 끊김) 노드가 스크립트를 다시 올린다."""

    def setUp(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.cam = FakeCam()
        patches = [mock.patch.object(bb, "find_camera_port", lambda v: "/dev/fake"),
                   mock.patch.object(bb, "open_camera", lambda port, protocol, log: (self.cam, None)),
                   mock.patch.object(bb, "REBOOT_WAIT", 0.0)]
        for p in patches:
            p.start()
            self.addCleanup(p.stop)
        self.node = bb.BlockBridge()
        self.addCleanup(self.node.destroy_node)
        self.clock = {"t": 1000.0}
        self.node.now = lambda: self.clock["t"]
        self.node.watch.started(self.clock["t"])

    def tick(self, text="", dt=0.5):
        if text:
            self.cam.out.append(text)
        self.clock["t"] += dt
        self.node.poll()

    def test_traceback_reuploads_same_script(self):
        self.assertEqual(len(self.cam.execs), 1)
        self.tick("BLOCKS OBJ@200,184;px=2127\n")
        self.tick("Traceback (most recent call last):\nRuntimeError: Frame capture has timed out.\n")
        self.tick("OpenMV v4.4.2; MicroPython v1.19-omv-r6; OPENMV4-STM32H743\n", dt=0.5)
        self.assertEqual(len(self.cam.execs), 1)                  # 남은 줄을 잠깐 기다린다
        self.tick(dt=0.6)
        self.assertEqual(len(self.cam.execs), 2)
        self.assertEqual(self.cam.execs[1], self.cam.execs[0])    # 같은 글(카메라 값 넣은 것)을 다시 올린다
        self.tick("BLOCKS\n")
        self.tick(dt=5.0)
        self.assertEqual(len(self.cam.execs), 2)                  # 다시 살아나면 더 올리지 않는다

    def test_silence_reuploads_and_restart_can_be_off(self):
        self.tick("BLOCKS\n")
        self.tick(dt=10.0)
        self.assertEqual(len(self.cam.execs), 1)
        self.tick(dt=6.0)                                          # BLOCKS 16초 없음
        self.assertEqual(len(self.cam.execs), 2)
        self.node.restart = False
        self.tick(dt=30.0)
        self.assertEqual(len(self.cam.execs), 2)


class BlockBridgeOpenRetryTest(unittest.TestCase):
    """처음 열 때 실패해도(버전 답 없음·포트가 아직 안 풀림) 몇 번 다시 시도한다. 계속 실패하면 예전처럼 오류를 낸다."""

    def setUp(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.cam = FakeCam()
        self.tries = 0
        for p in (mock.patch.object(bb, "find_camera_port", lambda v: "/dev/fake"),
                  mock.patch.object(bb, "REBOOT_WAIT", 0.0),
                  mock.patch.object(bb, "OPEN_WAIT", 0.0)):
            p.start()
            self.addCleanup(p.stop)

    def opener(self, fails):
        def open_camera(port, protocol, log):
            self.tries += 1
            if self.tries <= fails:
                raise RuntimeError("Failed to connect: Resync failed")
            return self.cam, None
        return open_camera

    def test_succeeds_on_third_try(self):
        with mock.patch.object(bb, "open_camera", self.opener(2)):
            node = bb.BlockBridge()
            self.addCleanup(node.destroy_node)
        self.assertEqual(self.tries, 3)
        self.assertEqual(len(self.cam.execs), 1)

    def test_gives_up_after_tries(self):
        with mock.patch.object(bb, "open_camera", self.opener(99)):
            with self.assertRaises(RuntimeError):
                bb.BlockBridge()
        self.assertEqual(self.tries, bb.OPEN_TRIES)


if __name__ == "__main__":
    unittest.main()
