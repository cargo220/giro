import os
import tempfile
import unittest

import cell_check


class CellCheckTest(unittest.TestCase):
    def setUp(self):
        # 가짜 /proc: 123번이 /dev/ttyUSB0를 열고 있다. 링크 대상이 없는 장치여도 된다.
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.proc = os.path.join(self.tmp.name, "proc")
        os.makedirs(os.path.join(self.proc, "123", "fd"))
        os.symlink("/dev/ttyUSB0", os.path.join(self.proc, "123", "fd", "3"))
        # 꽂힌 장치 대신 쓰는 임시 파일. 실물 포트는 열지 않는다.
        self.dev = {}
        for name in ("ctrl1", "ctrl2", "cam1"):
            path = os.path.join(self.tmp.name, "dev-" + name)
            open(path, "w").close()
            self.dev[name] = os.path.realpath(path)
        os.symlink(self.dev["ctrl1"], os.path.join(self.proc, "123", "fd", "4"))
        with open(os.path.join(self.proc, "123", "cmdline"), "wb") as f:
            f.write(b"python3\0arm_teleop.py\0--arm\0arm1\0")
        # 읽을 수 없는 pid와 숫자가 아닌 항목은 건너뛴다
        os.makedirs(os.path.join(self.proc, "456"))
        os.makedirs(os.path.join(self.proc, "self"))

    def test_holders_finds_process_by_fd_link(self):
        self.assertEqual(cell_check.holders("/dev/ttyUSB0", self.proc), [(123, "python3 arm_teleop.py --arm arm1")])
        self.assertEqual(cell_check.holders("/dev/ttyUSB9", self.proc), [])

    def test_holders_truncates_command_to_80_chars(self):
        with open(os.path.join(self.proc, "123", "cmdline"), "wb") as f:
            f.write(b"x" * 200 + b"\0")
        self.assertEqual(len(cell_check.holders("/dev/ttyUSB0", self.proc)[0][1]), 80)

    def test_check_reports_unknown_line(self):
        problems = cell_check.check(["line1", "line9"], self.proc)
        self.assertTrue(any("line9" in p for p in problems))

    def test_check_reports_holder(self):
        cfg = {"controllers": {"ctrl1": {"port": self.dev["ctrl1"]}, "ctrl2": {"port": self.dev["ctrl2"]}},
               "cameras": {"cam1": {"port": self.dev["cam1"]}},
               "lines": {"line1": {"controller": "ctrl1", "camera": "cam1"}}}
        problems = cell_check.check(["line1"], self.proc, cfg=cfg)
        self.assertEqual(len(problems), 1)
        self.assertIn("ctrl1", problems[0])
        self.assertIn("pid 123", problems[0])
        self.assertIn("arm_teleop.py", problems[0])

    def test_check_reports_shared_controller(self):
        cfg = {"controllers": {"ctrl1": {"port": self.dev["ctrl2"]}}, "cameras": {"cam1": {"port": self.dev["cam1"]}},
               "lines": {"a": {"controller": "ctrl1", "camera": "cam1"}, "b": {"controller": "ctrl1", "camera": "cam1"}}}
        problems = cell_check.check(["a", "b"], self.proc, cfg=cfg)
        self.assertTrue(any("같은 컨트롤러" in p for p in problems))

    def test_check_passes_when_free(self):
        cfg = {"controllers": {"ctrl1": {"port": self.dev["ctrl2"]}}, "cameras": {"cam1": {"port": self.dev["cam1"]}},
               "lines": {"a": {"controller": "ctrl1", "camera": "cam1"}}}
        self.assertEqual(cell_check.check(["a"], self.proc, cfg=cfg), [])

    def test_check_reports_unplugged_device(self):
        missing = os.path.join(self.tmp.name, "dev-none")
        cfg = {"controllers": {"ctrl1": {"port": missing}}, "cameras": {"cam1": {"port": self.dev["cam1"]}},
               "lines": {"a": {"controller": "ctrl1", "camera": "cam1"}}}
        problems = cell_check.check(["a"], self.proc, cfg=cfg)
        self.assertEqual(problems, ["ctrl1(%s)이 꽂혀 있지 않다" % missing])


if __name__ == "__main__":
    unittest.main()
