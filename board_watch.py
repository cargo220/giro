# 카메라 보드 스크립트가 죽었는지 보고, 다시 올릴 때를 정한다. block_bridge_node.py가 쓴다.
# 보드는 스크립트가 예외로 멈추면 Traceback을 찍고 REPL(OpenMV v… 배너)로 돌아간다. 그러면 BLOCKS가 끊겨 라인이 선다.
# 2026-12-10 cam1 셀에서 "RuntimeError: Frame capture has timed out"으로 한 번 그렇게 멈췄다.
#
# - Traceback이나 REPL 배너를 보면, 남은 줄이 다 오게 wait_sec 기다렸다가 다시 올린다.
# - BLOCKS가 silent_sec 넘게 없으면 다시 올린다. 보드가 스스로 센서를 다시 켜는 공백(약 6초)보다 길게 둔다.
# - window_sec 안에 max_restarts번 다시 올렸으면 그만둔다(카메라가 빠졌을 때 끝없이 되풀이하지 않게). 창이 지나면 다시 한다.
# 시각은 밖에서 받는다(시험에서 가짜 시계를 쓴다).


class BoardWatch:
    def __init__(self, silent_sec=15.0, wait_sec=1.0, max_restarts=5, window_sec=600.0):
        self.silent_sec = silent_sec
        self.wait_sec = wait_sec
        self.max_restarts = max_restarts
        self.window_sec = window_sec
        self.last_alive = None      # 마지막 BLOCKS나 (다시) 올린 시각
        self.dead_since = None      # Traceback·배너를 처음 본 시각
        self.restarts = []          # 다시 올린 시각들(처음 올린 것은 뺀다)
        self.first = True
        self.gave_up = False

    def started(self, now):
        """스크립트를 올렸다(처음이나 다시)."""
        if self.first:
            self.first = False
        else:
            self.restarts.append(now)
        self.last_alive = now
        self.dead_since = None

    def on_blocks(self, now):
        self.last_alive = now
        self.dead_since = None

    def on_line(self, line, now):
        """BLOCKS가 아닌 보드 줄."""
        if line.startswith("Traceback") or line.startswith("OpenMV v"):
            if self.dead_since is None:
                self.dead_since = now

    def should_restart(self, now):
        """지금 다시 올려야 하면 까닭(글), 아니면 None."""
        self.restarts = [t for t in self.restarts if now - t < self.window_sec]
        if len(self.restarts) >= self.max_restarts:
            self.gave_up = True
            return None
        self.gave_up = False
        if self.dead_since is not None and now - self.dead_since >= self.wait_sec:
            return "보드 오류로 스크립트가 멈췄다"
        if self.last_alive is not None and now - self.last_alive >= self.silent_sec:
            return "BLOCKS가 %.0f초 넘게 없다" % self.silent_sec
        return None
