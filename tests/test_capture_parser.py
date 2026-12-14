import base64
import unittest

import capture_dataset as cd


def frame(seq, rows, w=2, h=2):
    lines = ["FRAME %d %d %d 8333 0.0" % (seq, w, h)]
    for y, data in enumerate(rows):
        lines.append("ROW %d %s" % (y, data))
    lines.append("END %d" % seq)
    return "\n".join(lines) + "\n"


GOOD = base64.b64encode(b"\x00\x01\x02\x03").decode()


class FrameParserTest(unittest.TestCase):
    """시리얼에서 깨진 줄이 와도 그 프레임만 버리고 계속 돈다(2026-12-14 M3 촬영 중 도구가 죽음)."""

    def test_broken_row_drops_only_that_frame(self):
        p = cd.FrameParser()
        # 2026-12-14에 난 것처럼 base64 글자 수가 맞지 않는 줄
        frames, _ = p.feed(frame(1, [GOOD, GOOD[:-3]]))
        self.assertEqual(frames, [])
        self.assertEqual(p.broken, 1)
        frames, _ = p.feed(frame(2, [GOOD, GOOD]))
        self.assertEqual([f["seq"] for f in frames], [2])       # 다음 프레임은 그대로 받는다

    def test_garbled_header_and_text(self):
        p = cd.FrameParser()
        frames, messages = p.feed("FRAME 3 2 x 8333 0.0\nROW 0 %s\nEND 3\n카메라 준비\n" % GOOD)
        self.assertEqual(frames, [])
        self.assertIn("카메라 준비", messages)
        self.assertEqual(p.feed(frame(4, [GOOD, GOOD]))[0][0]["seq"], 4)
        frames, _ = p.feed(frame(5, [GOOD, "@@@@"]))              # base64가 아닌 글자
        self.assertEqual(frames, [])


if __name__ == "__main__":
    unittest.main()
