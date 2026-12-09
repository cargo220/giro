# 시험용 가짜 다기능 컨트롤러. 실물 포트를 열지 않고 시리얼처럼 write/read로 말한다.
# 이동 명령은 받은 순서대로 한 줄씩 실행하고, 줄마다 걸리는 시간이 지나야 결과가 반영된다.
# 시간은 FakeClock이 정한다. 시험이 advance()로 흘려 보낸다.

import re
from copy import deepcopy

import serial

HOME_POSE = {"x": 198.67, "y": 0.0, "z": 230.72, "a": 0.0, "b": 0.0, "c": 0.0}
ARM_MOVE_SEC = 0.2
HOME_SEC = 1.0
JOINT_OF = {"X": "J1", "Y": "J2", "Z": "J3", "A": "J4", "B": "J5", "C": "J6"}
PUMP_OF = {"S1000": 1000, "S500": 500, "S0": 0}
WORD_RE = re.compile(r"([A-Z])(-?\d+(?:\.\d+)?)")


class FakeClock:
    def __init__(self):
        self._t = 0.0
        self._listeners = []   # 시간이 흐르면 부를 것. 가짜 시리얼이 결과를 바로 반영한다

    def now(self):
        return self._t

    def advance(self, sec):
        self._t += sec
        for fn in self._listeners:
            fn()

    def __call__(self):
        return self._t


class FakeSerial:
    def __init__(self, clock, state="Idle"):
        self.port = "fake"
        self.clock = clock
        self.state = state
        self.pose = dict(HOME_POSE)
        self.d = 0.0
        self.pump = 0
        self.joints = {"J%d" % i: 0.0 for i in range(1, 7)}
        self.log = []
        self.history = []
        self.silent = False
        self.sding = False
        self.reject_next = None
        self.fail = False
        self.frozen = None   # freeze()로 멈춘 상태(Hold·Alarm·Home). 그동안 줄의 이동은 실행하지 않는다
        self._frozen_at = 0.0
        self._in = b""
        self._out = b""
        self._queue = []     # {"start", "end", "kind", "apply"}. 앞의 것부터 실행한다
        self._last_end = 0.0
        clock._listeners.append(self._tick)

    # ----- 시리얼 모양 -----
    def write(self, data):
        self._check()
        self._tick()
        self._in += data
        while self._in:
            if self._in[:1] == b"~":
                self._in = self._in[1:]
                self._command("~")
            elif b"\n" in self._in:
                raw, self._in = self._in.split(b"\n", 1)
                line = raw.decode("utf-8", "replace").strip()
                if line:
                    self._command(line)
            else:
                break
        return len(data)

    def read(self, n=1):
        self._check()
        self._tick()
        out, self._out = self._out[:n], self._out[n:]
        return out

    def readline(self):
        self._check()
        self._tick()
        head, sep, rest = self._out.partition(b"\n")
        if not sep:
            return b""
        self._out = rest
        return head + sep

    def reset_input_buffer(self):
        self._out = b""

    def freeze(self, state):
        """state로 멈춘다(일시 정지 버튼, 알람, 끝나지 않는 원점 복귀 흉내). 줄에 남은 이동은 풀릴 때까지
        실행하지 않는다. None이면 풀고, 멈춰 있던 시간만큼 남은 이동을 미룬다."""
        now = self.clock()
        if state is None:
            if self.frozen is not None:
                pause = now - self._frozen_at
                for q in self._queue:
                    q["start"] += pause
                    q["end"] += pause
                if self._queue:
                    self._last_end += pause
                self.frozen = None
                self.state = "Idle"
                self._tick()
            return
        self.frozen, self._frozen_at, self.state = state, now, state

    def close(self):
        pass

    # ----- 안쪽 -----
    def _check(self):
        if self.fail:
            raise serial.SerialException("fake: 포트가 끊겼다")

    def _reply(self, line):
        self._out += (line + "\r\n").encode()

    def _tick(self):
        if self.frozen is not None:
            self.state = self.frozen
            return
        now = self.clock()
        while self._queue and self._queue[0]["end"] <= now:
            self._queue.pop(0)["apply"]()
        if self._queue:
            self.state = "Home" if self._queue[0]["kind"] == "home" else "Run"
        elif self.state in ("Run", "Home"):
            self.state = "Idle"

    def _enqueue(self, kind, sec, apply):
        start = max(self.clock(), self._last_end)
        self._last_end = start + sec
        self._queue.append({"start": start, "end": self._last_end, "kind": kind, "apply": apply})
        self._tick()

    def _status_line(self):
        j, p = self.joints, self.pose
        return ("<%s,Angle(ABCDXYZ):%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
                "Cartesian coordinate(XYZ RxRyRz):%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
                "Pump PWM:%d,Valve PWM:0,Motion_MODE:0>" % (
                    self.state, j["J4"], j["J5"], j["J6"], self.d, j["J1"], j["J2"], j["J3"],
                    p["x"], p["y"], p["z"], p["a"], p["b"], p["c"], self.pump))

    def _command(self, line):
        self.log.append(line)
        self.history.append((line, deepcopy(self.pose)))
        line = re.sub(r"^@\d+", "", line)
        if line == "?":
            if self.silent:
                return
            self._reply("ok")
            self._reply(self._status_line())
            return
        if line == "~":
            if self.frozen == "Hold":
                self.freeze(None)
            elif self.state == "Hold":
                self.state = "Idle"
            self._reply("ok")
            return
        if line == "$H":
            self._enqueue("home", HOME_SEC, lambda: self.pose.update(HOME_POSE))
            self._reply("ok")
            return
        if line.startswith("M3 "):
            self.pump = PUMP_OF.get(line.split()[1], self.pump)
            self._reply("ok")
            return
        if line.startswith(("M20 ", "M21 ")):
            self._move(line)
            return
        self._reply("ok")

    def _move(self, line):
        if self.sding:
            self.sding = False
            self._reply("SDing")
            return
        if self.reject_next is not None:
            reply, self.reject_next = self.reject_next, None
            self._reply(reply)
            return
        self._reply("ok")
        if self.state in ("Hold", "Alarm"):
            return
        head, *words = line.split()
        relative = words[0] == "G91"
        vals = {k: float(v) for k, v in WORD_RE.findall(" ".join(words[2:]))}
        feed = vals.get("F", 2000.0)
        if head == "M20":
            def apply():
                for k, key in (("X", "x"), ("Y", "y"), ("Z", "z"), ("A", "a"), ("B", "b"), ("C", "c")):
                    if k in vals:
                        self.pose[key] = self.pose[key] + vals[k] if relative else vals[k]
            self._enqueue("arm", ARM_MOVE_SEC, apply)
        elif "D" in vals:
            def apply():
                self.d = self.d + vals["D"] if relative else vals["D"]
            self._enqueue("belt", abs(vals["D"]) / feed * 60.0, apply)
        else:
            def apply():
                for k, v in vals.items():
                    if k in JOINT_OF:
                        j = JOINT_OF[k]
                        self.joints[j] = self.joints[j] + v if relative else v
            self._enqueue("joint", ARM_MOVE_SEC, apply)
