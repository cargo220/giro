import struct
import unittest

import omv_legacy as ol


class FakeBoard:
    """OpenMV 옛 프로토콜 보드 흉내. 명령 머리(6바이트)를 받으면 답을 들어올 바이트에 붙인다.
    leftover는 앞 프로그램이 다 읽지 못한 답처럼, 다음 명령의 답보다 먼저 들어온다.
    stuck이면 엉뚱한 길이를 요청받은 보드처럼 요청 없이 끝없이 보낸다."""

    def __init__(self, stdout=b"", running=False, leftover=b"", stuck=False):
        self.stdout = stdout
        self.running = running
        self.leftover = leftover
        self.stuck = stuck
        self.inbox = b""
        self.commands = []
        self.timeout = 1.0
        self._head = b""

    def write(self, data):
        if len(data) == 6 and data[0] == ol.CMD:
            op, length = struct.unpack("<BI", data[1:])
            self.commands.append((op, length))
            self.inbox += self.leftover
            self.leftover = b""
            self.inbox += self.answer(op, length)

    def answer(self, op, length):
        if op == ol.TX_BUF_LEN:
            return struct.pack("<I", len(self.stdout))
        if op == ol.TX_BUF:
            out, self.stdout = self.stdout[:length], self.stdout[length:]
            return out
        if op == ol.SCRIPT_RUNNING:
            return struct.pack("<I", 1 if self.running else 0)
        if op == ol.SCRIPT_STOP:
            self.running = False
        if op == ol.FRAME_SIZE:
            return struct.pack("<III", 0, 0, 0)
        return b""

    def read(self, n):
        if self.stuck:
            return b"Exception: IDE interrupt\r\n"[:1] * n
        out, self.inbox = self.inbox[:n], self.inbox[n:]
        return out

    def flush(self):
        pass

    def reset_input_buffer(self):
        self.inbox = b""

    def close(self):
        pass


def camera(board):
    cam = ol.LegacyCamera("/dev/fake")
    cam.serial = board
    cam.stuck_sec = 0.05
    return cam


class DesyncTest(unittest.TestCase):
    """2026-12-15 셀을 Ctrl+C로 닫다가 cam1 노드가 출력을 읽던 중 끊겨, 남은 글자("\\n벨…")를 출력 길이(약 28억)로
    읽고 그만큼 요청했다. 보드는 그 길이를 다 보낼 때까지 1초에 87만 바이트씩 멈추지 않고 보내, 다음 셀과 촬영 도구가
    모두 첫 응답부터 어긋나 죽었다(USB를 다시 꽂아야 풀림)."""

    def test_text_as_length_is_not_requested(self):
        board = FakeBoard(stdout=b"BLOCKS\n", leftover="\n벨트 색 a -0.4 b -3.0, 상자 다시 정함\n".encode())
        cam = camera(board)
        with self.assertRaises(IOError) as ctx:
            cam.read_stdout()
        self.assertNotIsInstance(ctx.exception, ol.CameraStuck)
        self.assertNotIn(ol.TX_BUF, [op for op, _ in board.commands])     # 엉뚱한 길이를 보드에 요청하지 않는다
        self.assertEqual(board.inbox, b"")                                 # 남은 답을 다 버렸다
        self.assertEqual(cam.read_stdout(), "BLOCKS\n")                    # 다음 명령부터는 맞는다

    def test_stop_goes_on_after_desync(self):
        board = FakeBoard(running=True, leftover="\n벨트 색 a 0.0 b -3.6\n".encode())
        cam = camera(board)
        cam.stop(timeout=2.0)
        self.assertNotIn(ol.TX_BUF, [op for op, _ in board.commands])
        self.assertFalse(board.running)

    def test_stuck_board_found_on_connect(self):
        board = FakeBoard(stuck=True)
        cam = camera(board)
        with self.assertRaises(ol.CameraStuck) as ctx:
            cam._drain()
        self.assertIn("USB", str(ctx.exception))
        self.assertEqual(board.timeout, 1.0)                               # 읽기 시간 한도를 되돌린다

    def test_stuck_board_stops_stop(self):
        cam = camera(FakeBoard(running=True, stuck=True))
        with self.assertRaises(ol.CameraStuck):
            cam.stop(timeout=2.0)

    def test_garbage_frame_size_is_not_requested(self):
        board = FakeBoard(leftover=b"\n\xeb\xb2\xa8 abcdefghijklmnop")
        cam = camera(board)
        with self.assertRaises(IOError):
            cam.read_frame()
        self.assertNotIn(ol.FRAME_DUMP, [op for op, _ in board.commands])
        self.assertIsNone(cam.read_frame())                                # 어긋난 것을 버린 뒤에는 맞게 답한다

    def test_quiet_line_drains_nothing(self):
        self.assertEqual(camera(FakeBoard())._drain(), 0)


if __name__ == "__main__":
    unittest.main()
