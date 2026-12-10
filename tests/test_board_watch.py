import unittest

from board_watch import BoardWatch


class BoardWatchTest(unittest.TestCase):
    """보드 스크립트가 죽으면(Traceback, REPL로 돌아감, BLOCKS가 오래 끊김) 다시 올릴 때를 정한다."""

    def test_traceback_restarts_after_short_wait(self):
        w = BoardWatch(silent_sec=15.0, wait_sec=1.0)
        w.started(0.0)
        w.on_blocks(5.0)
        w.on_line("Traceback (most recent call last):", 6.0)
        w.on_line('File "<stdin>", line 153, in <module>', 6.0)
        self.assertIsNone(w.should_restart(6.5))                  # 남은 줄이 다 올 때까지 잠깐 기다린다
        self.assertIn("보드 오류", w.should_restart(7.1))
        w.started(7.2)
        self.assertIsNone(w.should_restart(8.0))

    def test_repl_banner_counts_as_dead(self):
        w = BoardWatch(wait_sec=1.0)
        w.started(0.0)
        w.on_line("OpenMV v4.4.2; MicroPython v1.19-omv-r6; OPENMV4-STM32H743", 3.0)
        self.assertIn("보드 오류", w.should_restart(4.5))

    def test_silence_restarts_but_board_recovery_gap_does_not(self):
        w = BoardWatch(silent_sec=15.0)
        w.started(0.0)
        w.on_blocks(10.0)
        w.on_line("센서 다시 켬: Frame capture has timed out.", 13.0)   # 보드가 스스로 복구하는 중(약 6초 공백)
        self.assertIsNone(w.should_restart(17.0))
        w.on_blocks(17.0)
        self.assertIsNone(w.should_restart(31.0))
        self.assertIn("15초", w.should_restart(32.5))
        # 켠 뒤 첫 BLOCKS 전에도 같은 기준으로 본다(스크립트가 시작부터 멈춘 경우)
        w = BoardWatch(silent_sec=15.0)
        w.started(100.0)
        self.assertIsNone(w.should_restart(110.0))
        self.assertIsNotNone(w.should_restart(116.0))

    def test_gives_up_after_too_many_restarts(self):
        w = BoardWatch(silent_sec=15.0, max_restarts=3, window_sec=600.0)
        t = 0.0
        w.started(t)
        reasons = []
        for _ in range(5):
            t += 20.0
            r = w.should_restart(t)
            reasons.append(r)
            if r:
                w.started(t)
        self.assertEqual(sum(1 for r in reasons if r), 3)          # 10분 안에 세 번까지만
        self.assertTrue(w.gave_up)
        self.assertIsNone(w.should_restart(t + 100.0))
        # 창이 지나면 다시 시도한다
        self.assertIsNotNone(w.should_restart(t + 700.0))

    def test_normal_lines_do_not_trigger(self):
        w = BoardWatch(wait_sec=1.0)
        w.started(0.0)
        w.on_line("벨트 색 a -1.0 b -4.4, 상자 다시 정함", 1.0)
        w.on_blocks(1.5)
        self.assertIsNone(w.should_restart(3.0))


if __name__ == "__main__":
    unittest.main()
