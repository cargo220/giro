import os
import tempfile
import unittest
from pathlib import Path

import camera_link as cl

H7 = "usb-OpenMV_OpenMV_Virtual_Comm_Port_in_FS_Mode_337B327C3233-if00"
RT = "usb-MicroPython_Board_in_FS_mode_e6614103e7-if00"


class GuessProtocolTest(unittest.TestCase):
    """펌웨어 버전 답으로 방식을 고르고, 답이 없으면(앞 스크립트가 덜 멈춤 등) 장치 이름으로 고른다.
    2026-12-10 17:38 cam2가 버전에 답하지 못해 new 방식으로 붙으려다 'Resync failed'로 노드가 죽었다."""

    def test_by_version(self):
        self.assertEqual(cl.guess_protocol("/dev/x", (4, 4, 2)), "legacy")
        self.assertEqual(cl.guess_protocol("/dev/x", [4, 5, 9]), "new")

    def test_no_answer_uses_device_name(self):
        with tempfile.TemporaryDirectory() as tmp:
            by_id = Path(tmp)
            tty = by_id / "ttyACM1"
            tty.write_text("")
            os.symlink(tty, by_id / H7)
            self.assertEqual(cl.guess_protocol(str(by_id / H7), None, by_id), "legacy")
            self.assertEqual(cl.guess_protocol(str(tty), None, by_id), "legacy")     # 장치 경로로 줘도 by-id에서 찾는다
            rt_tty = by_id / "ttyACM2"
            rt_tty.write_text("")
            os.symlink(rt_tty, by_id / RT)
            self.assertEqual(cl.guess_protocol(str(rt_tty), None, by_id), "new")
            self.assertEqual(cl.guess_protocol(str(by_id / "ttyUSB9"), None, by_id), "new")   # 모르면 예전처럼 new


if __name__ == "__main__":
    unittest.main()
