"""다기능 컨트롤러 하나(벨트 D축 + 그 컨트롤러의 팔)를 포트 하나로 다룬다. ROS는 쓰지 않는다.

시리얼은 tick() 안에서만 만진다. speed()·submit() 같은 바깥 호출은 잠금 아래 요청만 남긴다.
tick() 한 번: ? 쓰기 → 읽기 → 상태·메시지 갱신 → 팔 단계 진행 → 벨트 한 칸.
팔과 벨트는 번갈이 없이 들어오는 대로 보낸다. 그래서 팔 단계가 끝났는지는 Idle이 아니라
목표 도착(상태 줄 좌표가 목표와 0.5 mm(°) 안으로 두 번 연속)으로 본다.

벨트 잡기: 다른 컨트롤러의 팔이 이 벨트 위 자리를 쓸 때 hold()로 세워 달라고 한다.
잡힌 동안 벨트 명령은 마지막 것만 들고 있다가 모든 잡기가 풀리면 적용한다.
이 컨트롤러의 팔이 남의 벨트를 잡을 때는 노드가 넣어 주는 request_hold·foreign_held를 쓴다.
"""
import math
import re
import threading
import time

import serial

import cell_jobs
import cell_state
import conveyor
import mirobot as mb

POLL = conveyor.EXBOX_POLL       # 상태 묻기 주기
NO_REPLY_SEC = 1.0               # 이만큼 상태 줄이 없으면 NoReply
REJECT_SEC = 0.4                 # 보낸 뒤 이만큼 지나 Idle인데 안 닿았으면 받지 않은 이동
TIMEOUT_MARGIN_SEC = 5.0         # 거리 ÷ 속도로 잡은 예상 도착에 더하는 여유. 실패 기준이 아니라 끊겼을 때 남의 벨트를 잡아 둘 시각이다
STALL_SEC = 10.0                 # 팔 이동 중 팔이 이만큼 그대로이거나 상태 줄이 없으면 실패(시간 제한은 없다, 2026-12-15 Lee)
ARRIVE_TOL = 0.5                 # 도착으로 보는 거리(mm)와 각도(°)
ARRIVE_HITS = 2                  # 이만큼 연속으로 읽혀야 도착
RESUME_SEC = 1.5                 # ~를 보낸 뒤 이만큼 넘게 Hold면 실패
HOLD_LEASE_SEC = 1.5             # 잡기 요청이 이만큼 넘게 안 오면 풀림
HOLD_REPEAT_SEC = 0.5            # 남의 벨트 잡기 요청을 다시 보내는 주기
HOLD_WAIT_SEC = 2.0              # 이 안에 남의 벨트가 서지 않으면 작업 실패
OWN_STILL_WAIT_SEC = 5.0         # 팔을 움직이기 전에 자기 벨트가 이 안에 서지 않으면 작업 실패
MOTION_KINDS = ("move", "jog", "jog_joint")
STOPPED_SEC = 0.3                # D축 위치가 이만큼 그대로면 벨트가 선 것
BELT_END_TOL = 0.05              # 보낸 벨트 이동이 끝났다고 보는 D축 거리(mm)
ARM_STILL_SEC = 1.5              # 실패한 작업의 남의 벨트는 팔이 이만큼 그대로일 때 놓는다
STILL_TOL = 0.05                 # 팔이 "그대로"로 보는 좌표·관절 차이(mm, °)
ARM_IDLE_SEC = 0.3               # 벨트가 돌아 상태가 Run이어도 팔 좌표·관절이 이만큼 그대로면 팔은 Idle로 알린다
HOME_TIMEOUT_SEC = 60.0          # 원점 복귀가 이만큼 넘게 끝나지 않으면 실패
CLOSE_HOLD_SEC = 3.0             # 닫을 때 남의 벨트 잡기를 이어 가는 최대 시간(보낸 팔 이동의 기한까지)
STOP_STATES = ("Alarm", "Hold")  # 팔 단계 중에 읽히면 그 단계를 바로 실패시키는 상태
LOG_KEEP = 20
STOPPED = "멈춤"
EPS = 1e-6                       # 0.05초씩 더한 시계의 부동소수 오차

STATUS_CMD = b"?\r\n"
D_RE = re.compile(rb"D(-?[\d.]+)")
F_RE = re.compile(rb"F(\d+)")
POSE_KEYS = ("x", "y", "z", "a", "b", "c")


def _angle(d):
    """각도 차이를 -180~180으로 접는다."""
    return (d + 180.0) % 360.0 - 180.0


def _done(cmd, ok, reason):
    cid, op = (cmd.get("id"), cmd.get("op")) if isinstance(cmd, dict) else (None, None)
    return {"id": cid, "op": op, "ok": ok, "reason": reason}


class _Wire:
    """mirobot.Arm이 명령 글자를 만들고, 보내기는 CellController가 한다(포트를 직접 만지지 않게)."""

    def __init__(self, owner):
        self.owner = owner

    def send(self, _address, command):
        self.owner._write((command + "\r\n").encode("utf-8"))

    def send_raw(self, _address, data):
        self.owner._write(data.encode("utf-8"))


class CellController:
    def __init__(self, ser, line, arm, load_cfg, load_poses, load_calib, clock=time.time, sleep=time.sleep,
                 state_path=None):
        self.ser = ser
        self.line = line
        self.arm = arm
        # 셀 상태 변수 파일(cell_state.py). 롤러 위 원기둥이 있는지(roller_occupied)를 작업 결과로 바꾼다.
        self.state_path = state_path
        # 작업마다 다시 읽는다. load_calib(part)은 부품 이름("" = 기본)을 받는다.
        self.load_cfg = load_cfg
        self.load_poses = load_poses
        self.load_calib = load_calib
        self.clock = clock
        self.sleep = sleep           # close()가 남의 벨트 잡기를 이어 가며 기다릴 때 쓴다
        # 남의 벨트 잡기. 노드가 바꿔 끼운다.
        self.request_hold = lambda line, holder, on: None
        self.foreign_held = lambda line, holder: False
        self._wire = mb.Arm(_Wire(self), arm or "", None)
        self._lock = threading.RLock()
        self._thread = None
        self._running = False
        self._closed = False
        self._disconnected = False
        self._halted = False
        self._buf = b""
        self._status = None          # 마지막 상태 줄(parse_status 사전)
        self._status_at = None
        self._log = []               # [[번호, 줄]] 컨트롤러가 보낸 ok·상태 줄이 아닌 줄
        self._log_n = 0
        # 벨트
        self.value = 0
        self.position = None
        self._target = None          # 이어 보내는 칸이 끝날 D축 위치(belt_chunk)
        self._direction = 0
        self._belt_end = None        # 보낸 벨트 이동이 다 끝났을 때의 D축 위치. 끝나면 None
        self._belt_sent_at = None
        # 남은 벨트 이동은 칸만이거나 거리 이동 하나다(거리 이동은 벨트가 다 선 뒤에 나가고,
        # 그 뒤의 칸은 거리 이동이 끝나기를 기다린다). 그래서 한 방향이다.
        self._belt_feed = None       # 남은 벨트 이동 중 가장 느린 속도(mm/min)
        self._belt_dist = False      # 남은 벨트 이동이 거리 이동이다
        self._move_request = None
        self._home_requested = False
        self._d_last = None
        self._d_since = None         # D축 위치가 마지막으로 바뀐 시각
        # 자기 벨트 잡기
        self._holds = {}             # {잡은 쪽: 풀리는 시각}
        self._deferred = None        # ("speed", v) | ("move", mm, feed) | None
        # 팔 작업
        self._job = None
        self._done = []
        self._foreign = {}           # 이 작업이 잡은 남의 라인: 마지막 요청 시각
        # 실패한 작업이 잡았던 남의 라인. 보낸 팔 이동이 아직 남았을 수 있어 바로 놓지 않고
        # 잡기를 이어 가다가 팔이 멎으면 놓는다(_check_linger).
        self._linger = {}
        self._still_ref = None       # 팔 좌표·관절 비교 기준
        self._still_since = None     # 팔이 마지막으로 움직인 시각
        self._motion_deadline = None  # 마지막으로 보낸 팔 이동의 기한. 끊기거나 닫힐 때 잡기를 이어 갈 시각
        self._linger_until = None    # 포트가 끊긴 뒤 남의 벨트 잡기를 이어 갈 시각
        self._blocked_at = None      # 팔 이동이 줄에서 기다릴 수 있는 때(Hold·거리 이동·답 없음)를 마지막으로 본 시각

    # ----- 벨트 -----
    @property
    def state(self):
        """상태 줄의 상태. 포트 오류면 "Disconnected", 답이 없으면 None."""
        with self._lock:
            if self._disconnected:
                return "Disconnected"
            st = self._fresh(self.clock())
            return st["state"] if st else None

    @property
    def moving(self):
        """보낸 벨트 이동이 아직 남았거나, 보낼 이동이 기다리는 중이다(원점 복귀 중도 넣는다).
        팔 이동은 넣지 않는다."""
        with self._lock:
            if self._closed or self._disconnected:
                return False
            homing = self._status is not None and self._status["state"] == "Home"
            return (self._move_request is not None or self._belt_end is not None
                    or self._home_requested or homing)

    def speed(self, value):
        value = max(-conveyor.SPEED_LIMIT, min(conveyor.SPEED_LIMIT, int(value)))
        with self._lock:
            now = self.clock()
            self._expire_holds(now)
            reply = self._belt_reply(now)
            if not reply:
                if value == 0:
                    # 세우기는 답이 없어도 적용한다.
                    self.value, self._deferred = 0, None
                return ""
            if self._holds:
                self._deferred = ("speed", value)
                return "deferred"
            self.value = value
            return reply

    def stop(self):
        with self._lock:
            now = self.clock()
            self._expire_holds(now)
            if self._holds:
                # 잡힌 동안에도 바로 적용한다. 풀린 뒤 다시 돌 속도도 버린다.
                self.value, self._deferred = 0, None
                return self._belt_reply(now)
            return self.speed(0)

    def home(self):
        """원점 복귀($H)를 보낸다. 팔 전체가 움직이니 부르는 쪽에서 확인을 받는다."""
        with self._lock:
            now = self.clock()
            if not self._belt_reply(now):
                return ""
            if self._job is not None:
                return "busy"
            state = self._status["state"]
            if state == "Hold":
                # Hold 중에 보낸 $H는 쌓였다가 해제되는 순간 실행된다. 보내지 않는다.
                return "hold"
            if state == "Home":
                return "home"
            self.value, self._deferred = 0, None
            self._home_requested = True
            return "ok"

    def move(self, mm, feed=conveyor.EXBOX_MOVE_FEED):
        """벨트를 mm만큼 한 번에 옮긴다. 돌던 벨트는 세우고, 보낸 벨트 이동이 다 끝난 뒤에 보낸다."""
        mm, feed = float(mm), int(feed)
        with self._lock:
            now = self.clock()
            self._expire_holds(now)
            reply = self._belt_reply(now)
            if reply != "ok" or not math.isfinite(mm):
                return reply if reply != "ok" else ""
            if self._holds:
                self._deferred = ("move", mm, feed)
                return "deferred"
            self.value = 0
            self._move_request = (mm, feed)
            return "ok"

    # ----- 자기 벨트 잡기 -----
    def hold(self, holder):
        """잡기 요청. 받을 때마다 기한을 새로 연다."""
        with self._lock:
            now = self.clock()
            self._expire_holds(now)
            if not self._holds:
                # 잡히는 순간 돌던 속도(또는 기다리던 이동)를 들고 있다가 풀리면 다시 적용한다.
                if self._move_request is not None:
                    self._deferred = ("move",) + self._move_request
                    self._move_request = None
                elif self.value != 0:
                    self._deferred = ("speed", self.value)
                else:
                    self._deferred = None
                self.value = 0
            self._holds[holder] = now + HOLD_LEASE_SEC

    def release(self, holder):
        with self._lock:
            if self._holds.pop(holder, None) is not None and not self._holds:
                self._end_hold()

    def hold_state(self):
        with self._lock:
            now = self.clock()
            self._expire_holds(now)
            return {"line": self.line, "held_by": sorted(self._holds), "stopped": self._belt_stopped(now)}

    # ----- 팔 -----
    def submit(self, cmd):
        """작업을 받으면 None, 아니면 거절 이유. 거절도 done에 남긴다. 예외는 내지 않는다."""
        with self._lock:
            try:
                reason = self._submit(cmd)
            except Exception as exc:     # 바깥 입력이라 무엇이 와도 거절로만 알린다
                reason = "명령을 처리하지 못했다: %s %s" % (type(exc).__name__, exc)
            if reason is not None:
                self._done.append(_done(cmd, False, reason))
            return reason

    def arm_state(self):
        """팔의 상태. state는 팔 자신의 상태다: 작업 중이면 Run, Hold·Alarm·Home은 작업 중이어도 그대로,
        벨트만 돌아 컨트롤러가 Run이면 팔 좌표·관절이 0.3초 그대로일 때 Idle이다. ctrl_state는 상태 줄 그대로다."""
        with self._lock:
            now = self.clock()
            st = self._fresh(now)
            raw = None if (self._disconnected or st is None) else st["state"]
            if self._disconnected:
                state = "Disconnected"
            elif st is None:
                state = "NoReply"
            elif raw in mb.BLOCKED:
                state = raw
            elif self._job is not None:
                state = "Run"
            elif raw == "Run" and self._arm_still(now):
                state = "Idle"
            else:
                state = raw
            last, job = self._status, self._job
            return {
                "arm": self.arm,
                "state": state,
                "ctrl_state": raw,
                "pose": dict(last["pose"]) if last else None,
                "joints": dict(last["joints"]) if last else None,
                "d": last["d"] if last else None,
                "pump": last["pump"] if last else None,
                # step은 지금 하는 단계 번호(1부터)다. 벨트가 서기를 기다리는 단계(own_still)는 세지 않는다.
                "job": None if job is None else self._job_progress(job),
                "halted": self._halted,
                "roller_occupied": cell_state.load(self.state_path)["roller_occupied"],
                "log": [list(e) for e in self._log],
            }

    def pop_done(self):
        with self._lock:
            out, self._done = self._done, []
            return out

    # ----- 실행 -----
    def start(self):
        with self._lock:
            if self._thread is not None:
                return
            self._running = True
            self._thread = threading.Thread(target=self._loop, name="cell-%s" % self.line, daemon=True)
        self._thread.start()

    def close(self):
        """스레드를 멈추고 포트를 닫는다. 벨트는 세우되 흡착·팔에는 아무것도 보내지 않는다.
        남의 벨트를 잡고 있었으면 이미 보낸 팔 이동이 아직 갈 수 있어, 그 이동의 기한까지(길어야 3초)
        잡기를 이어 간 뒤 놓는다."""
        self._running = False
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=2.0)
        calls = []
        with self._lock:
            if self._closed:
                return
            self._closed = True
            self.value = 0
            now = self.clock()
            if self._job is not None:
                self._finish_job(False, "컨트롤러를 닫았다", calls)    # 잡은 남의 벨트는 _linger로 간다
            lines = list(self._linger)
            self._linger.clear()
            until = self._linger_until if self._disconnected else self._motion_deadline
            wait = min(max(0.0, until - now), CLOSE_HOLD_SEC) if lines and until is not None else 0.0
        self._call(calls)
        # 포트는 더 만지지 않고 잡기만 이어 간다. tick은 _closed라 아무것도 하지 않는다.
        end = now + wait
        while lines and self.clock() < end - EPS:
            self._call([(line, self.arm, True) for line in lines])
            self.sleep(max(0.0, min(HOLD_REPEAT_SEC, end - self.clock())))   # 음수면 time.sleep이 ValueError를 낸다
        self._call([(line, self.arm, False) for line in lines])
        try:
            self.ser.close()
        except Exception:
            pass

    def tick(self):
        if self._closed:
            return
        if self._disconnected:
            self._tick_disconnected()
            return
        # 노드 쪽 함수는 잠금 밖에서 부른다. _foreign은 tick을 도는 스레드만 바꾼다.
        held = {line: self._ask_foreign(line) for line in list(self._foreign)}
        calls = []
        with self._lock:
            if self._closed or self._disconnected:
                return
            now = self.clock()
            try:
                self._write(STATUS_CMD)
                self._read(now, calls)
                self._expire_holds(now)
                self._settle(now)
                self._renew_foreign(now, calls)
                if not self._halted:
                    self._step_job(now, held, calls)
                    self._step_belt(now)
                self._check_linger(now, calls)
            except serial.SerialException as exc:
                self._disconnect("포트 오류: %s" % exc, calls)
        self._call(calls)

    def _loop(self):
        # 끊긴 뒤에도 남의 벨트 잡기가 남았으면 그것을 이어 가려고 돈다(포트는 만지지 않는다).
        while self._running and not self._closed and (not self._disconnected or self._linger):
            t0 = time.monotonic()
            try:
                self.tick()
            except Exception as exc:
                calls = []
                with self._lock:
                    if self._disconnected:
                        # 끊긴 뒤 잡기를 이어 가다 오류가 났다. 더 하지 않는다(잡기 기한 1.5초로 풀린다).
                        self._linger.clear()
                    else:
                        # 고치지 못한 오류다. 포트를 더 다루지 않고 끊긴 것으로 둔다.
                        self._disconnect("내부 오류로 포트를 놓는다: %s %s" % (type(exc).__name__, exc), calls)
                self._call(calls)
            time.sleep(max(0.0, POLL - (time.monotonic() - t0)))

    # ----- 안쪽: 포트 -----
    def _write(self, data):
        if self._halted and data != STATUS_CMD:
            return       # SDing 뒤로는 ? 말고 보내지 않는다
        self.ser.write(data)

    def _read(self, now, calls):
        # 상태 줄이 두 번에 나뉘어 올 수 있어 마지막 조각은 다음 읽기까지 남긴다.
        self._buf += self.ser.read(4096)
        *lines, self._buf = self._buf.split(b"\n")
        for raw in lines:
            line = raw.decode("utf-8", "replace").strip()
            if not line or line == "ok":
                continue
            st = mb.parse_status(line)
            if st is not None:
                self._on_status(st, now)
                continue
            self._add_log(line)
            if line.startswith("SDing") and not self._halted:
                self._halt(calls)

    def _on_status(self, st, now):
        self._status, self._status_at = st, now
        self.position = st["d"]
        if self._d_last is None or abs(st["d"] - self._d_last) > EPS:
            self._d_last, self._d_since = st["d"], now
        ref = [st["pose"][k] for k in POSE_KEYS] + [st["joints"]["J%d" % i] for i in range(1, 7)]
        if self._still_ref is None or any(abs(a - b) > STILL_TOL for a, b in zip(ref, self._still_ref)):
            self._still_ref, self._still_since = ref, now
        cur = self._job["cur"] if self._job else None
        if cur is not None and cur["kind"] == "motion":
            cur["hits"] = cur["hits"] + 1 if self._arrived(cur, st) else 0

    def _fresh(self, now):
        if self._status is None or now - self._status_at > NO_REPLY_SEC:
            return None
        return self._status

    def _arm_still(self, now):
        """팔이 서 있다고 볼 수 있으면 True: 원점 복귀를 기다리지 않고, 실패한 작업이 남긴 잡기도 없고
        (보낸 팔 이동이 아직 줄에 있을 수 있다), 좌표·관절이 0.3초 그대로다."""
        return (not self._home_requested and not self._linger and self._still_since is not None
                and now - self._still_since >= ARM_IDLE_SEC - EPS)

    def _add_log(self, line):
        self._log_n += 1
        self._log.append([self._log_n, line])
        del self._log[:-LOG_KEEP]

    def _dead(self):
        return self._closed or self._disconnected or self._halted

    def _halt(self, calls):
        self._halted = True
        self.value, self._move_request, self._home_requested, self._deferred = 0, None, False, None
        if self._job is not None:
            self._finish_job(False, "컨트롤러가 SDing으로 답했다. 그 뒤로 아무것도 보내지 않는다"
                                    "(노드를 다시 띄워야 풀린다)", calls)

    def _disconnect(self, why, calls):
        self._disconnected = True
        self._add_log(why)
        self.value, self._move_request, self._home_requested, self._deferred = 0, None, False, None
        if self._job is not None:
            self._finish_job(False, "포트 오류로 컨트롤러와 끊겼다: %s" % why, calls)
        # 팔이 멎었는지 더 볼 수 없지만, 컨트롤러는 이미 받은 팔 이동을 끝까지 할 수 있다.
        # 노드는 살아 있으니 보낸 이동의 기한까지 잡기를 이어 간 뒤 놓는다. 기한이 지났어도
        # 잡기 기한(1.5초)만큼은 이어 간다(잡기를 그냥 끊었을 때보다 일찍 놓지 않게).
        now = self.clock()
        self._linger_until = max(self._motion_deadline or now, now + HOLD_LEASE_SEC)

    def _tick_disconnected(self):
        """끊긴 뒤의 tick. 포트는 만지지 않고 남의 벨트 잡기만 이어 가다가 기한이 되면 놓는다."""
        calls = []
        with self._lock:
            if self._closed or not self._linger:
                return
            now = self.clock()
            if now >= self._linger_until - EPS:
                for line in self._linger:
                    calls.append((line, self.arm, False))
                self._linger.clear()
            else:
                self._renew_foreign(now, calls)
        self._call(calls)

    def _call(self, calls):
        for line, holder, on in calls:
            try:
                self.request_hold(line, holder, on)
            except Exception as exc:
                with self._lock:
                    self._add_log("벨트 잡기 요청을 보내지 못했다(%s): %s" % (line, exc))

    def _ask_foreign(self, line):
        try:
            return bool(self.foreign_held(line, self.arm))
        except Exception:
            return False

    # ----- 안쪽: 벨트 -----
    def _belt_reply(self, now):
        """벨트 명령의 답. 답이 없거나 멈춘 컨트롤러면 "", 이동을 받지 않는 상태면 그 이름."""
        if self._dead():
            return ""
        st = self._fresh(now)
        if st is None:
            return ""
        return st["state"].lower() if st["state"] in mb.BLOCKED else "ok"

    def _expire_holds(self, now):
        gone = [h for h, until in self._holds.items() if now > until]
        for h in gone:
            del self._holds[h]
        if gone and not self._holds:
            self._end_hold()

    def _end_hold(self):
        deferred, self._deferred = self._deferred, None
        if deferred is None or self._dead():
            return
        if deferred[0] == "speed":
            self.value = deferred[1]
        else:
            self._move_request = (deferred[1], deferred[2])

    def _settle(self, now):
        """보낸 벨트 이동이 끝났는지 본다. D축이 끝 위치에 왔거나, 컨트롤러가 Idle(쌓인 명령 없음)이면 끝."""
        if self._belt_end is None or self._status is None:
            return
        if (abs(self._status["d"] - self._belt_end) <= BELT_END_TOL
                or (self._status["state"] == "Idle" and now - self._belt_sent_at >= REJECT_SEC - EPS)):
            self._belt_end, self._belt_feed, self._belt_dist = None, None, False

    def _belt_left_sec(self):
        """보낸 벨트 이동이 다 끝날 때까지 남은 시간(가장 느린 속도로 잡는다). 같은 줄의 팔 이동은 그 뒤에 선다."""
        if self._belt_end is None or self.position is None or not self._belt_feed:
            return 0.0
        return abs(self._belt_end - self.position) / self._belt_feed * 60.0

    def _belt_stopped(self, now):
        if self._dead() or self._fresh(now) is None or self._d_since is None:
            return False
        return (self.value == 0 and self._move_request is None and not self._home_requested
                and self._belt_end is None and now - self._d_since >= STOPPED_SEC - EPS)

    def _send_belt(self, cmd, now, dist=False):
        self._write(cmd)
        delta = float(D_RE.search(cmd).group(1))
        feed = max(int(F_RE.search(cmd).group(1)), 1)
        if self._belt_end is None:
            self._belt_end, self._belt_feed = self.position + delta, feed
        else:
            self._belt_end, self._belt_feed = self._belt_end + delta, min(self._belt_feed, feed)
        self._belt_dist = dist
        self._belt_sent_at = now

    def _after_home(self):
        # 다음 상태 줄이 Home으로 오기 전까지 벨트 이동을 보내지 않는다.
        # 벨트는 세운다(ExboxConveyor.home과 같다). 다시 돌리려면 속도를 새로 보낸다.
        if self._status is not None:
            self._status = dict(self._status, state="Home")
        self.value, self._target, self._belt_end, self._move_request = 0, None, None, None
        self._belt_feed, self._belt_dist = None, False

    def _step_belt(self, now):
        st = self._fresh(now)
        if st is None:
            return
        raw = st["state"]
        if self._home_requested:
            self._home_requested = False
            if raw == "Hold":
                # home()을 받은 뒤 Hold가 됐다. Hold 중의 $H는 쌓였다가 풀리는 순간 실행되니 버린다.
                self._add_log("Hold라 원점 복귀를 보내지 않았다")
                return
            self._wire.home()
            self._after_home()
            return
        if (self._move_request is not None and raw not in mb.BLOCKED and self._belt_end is None
                and self.position is not None):
            mm, feed = self._move_request
            self._move_request = None
            # 거리 이동 뒤 계속 돌리기는 그 이동이 끝난 자리에서 다시 잰다.
            self._target, self._direction = None, 0
            if abs(mm) >= 0.01:
                self._send_belt(b"M21 G91 G01 D%.2f F%d\r\n" % (mm, feed), now, dist=True)
        # 방향을 바꿀 때는 팔이 아니라 보낸 벨트 이동이 끝나기를 기다린다.
        belt_state = raw if raw in mb.BLOCKED else ("Run" if self._belt_end is not None else "Idle")
        cmd, self._target, self._direction = conveyor.belt_chunk(
            self.value, belt_state, self.position, self._target, self._direction)
        if cmd is not None:
            self._send_belt(cmd, now)

    # ----- 안쪽: 팔 작업 -----
    def _submit(self, cmd):
        if not isinstance(cmd, dict):
            return "명령 형식이 맞지 않는다(JSON 사전이 아니다)"
        op = cmd.get("op")
        if op == "stop":
            job = self._job
            if job is not None and not job["stop"]:
                # 남은 단계를 버린다. 이미 보낸 이동은 끝까지 가므로 그 도착을 본 뒤 작업을 끝낸다.
                job["stop"] = True
                job["steps"] = job["steps"][:job["i"] + (1 if job["cur"] else 0)]
            self._done.append(_done(cmd, True, ""))
            return None
        if self.arm is None:
            return "이 컨트롤러에는 팔이 없다"
        if self._closed:
            return "컨트롤러를 닫았다"
        if self._disconnected:
            return "포트 오류로 컨트롤러와 끊겼다. 노드를 다시 띄운다"
        if self._halted:
            return "컨트롤러가 SDing으로 답해 멈췄다. 노드를 다시 띄워야 풀린다"
        if self._job is not None:
            return "작업 중이라 받지 않는다(지금 %s %s)" % (self._job["id"], self._job["op"])
        try:
            cfg, poses = self.load_cfg(), self.load_poses()
        except Exception as exc:
            return "설정 파일을 읽지 못했다: %s %s" % (type(exc).__name__, exc)
        calib = None
        if op == "pick_place" and self._uses_coords(cmd):
            try:
                calib = self.load_calib(self._part(cmd))
            except Exception as exc:
                return "보정 파일을 읽지 못했다: %s %s" % (type(exc).__name__, exc)
        status = self._fresh(self.clock())
        try:
            steps = cell_jobs.plan_job(cmd, status, cell_jobs.settings(cfg, self.arm), poses, calib, self.line)
        except cell_jobs.JobRejected as exc:
            return str(exc)
        roller_after = None
        queue_line = place_name = None
        if op == "pick_place":
            # 롤러 위 원기둥 상태와 맞지 않는 작업(이미 있는데 놓기, 없는데 집기)은 받지 않는다
            why, roller_after = cell_state.roller_rule(cmd, cell_state.load(self.state_path)["roller_occupied"])
            if why:
                return why
            # 다른 라인 벨트 위 자리에 놓으면 성공했을 때 그 라인 순서 기록에 적는다(cell_state.queues)
            place = cmd.get("place")
            if isinstance(place, dict) and place.get("name"):
                place_name = place["name"]
                belt = (poses.get(place_name) or {}).get("belt")
                if belt and belt != self.line:
                    queue_line = belt
        if any(step[0] in MOTION_KINDS for step in steps):
            # 팔 이동은 자기 벨트가 선 뒤에 보낸다. 벨트가 M21 D 조각으로 도는 사이에 끼운 팔 이동(M20)을 컨트롤러가
            # 하지 않았다(2026-12-15 롤러 → basket_cyl: "Info,M20: Cartesian mode start.." 뒤 Idle로 실패).
            # 라인은 arm_busy를 보고 벨트를 세우지만 0.1~0.2초 늦으니 셀이 먼저 세우고 기다린다.
            steps = [("own_still",)] + list(steps)
        self._job = {"id": cmd.get("id"), "op": op, "steps": steps, "i": 0, "cur": None, "stop": False,
                     "roller_after": roller_after, "queue_line": queue_line,
                     "item": self._item(cmd, place_name) if queue_line else None}
        return None

    @staticmethod
    def _job_progress(job):
        off = 1 if job["steps"] and job["steps"][0][0] == "own_still" else 0
        n = len(job["steps"]) - off
        return {"id": job["id"], "op": job["op"], "step": max(1, min(job["i"] + 1 - off, n)), "steps": n}

    @staticmethod
    def _item(cmd, place_name):
        """순서 기록에 적을 한 줄. 작업에 실어 온 item(종류·색·생김새)에 집은·놓은 자리 이름을 붙인다."""
        item = dict(cmd.get("item") or {}) if isinstance(cmd.get("item"), dict) else {}
        pick = cmd.get("pick")
        if isinstance(pick, dict) and pick.get("name"):
            item.setdefault("pick", pick["name"])
        item["place"] = place_name
        return item

    @staticmethod
    def _uses_coords(cmd):
        return any(isinstance(cmd.get(k), dict) and "name" not in cmd[k] for k in ("pick", "place"))

    @staticmethod
    def _part(cmd):
        """보정 파일을 고를 부품 이름. pick의 part, 없으면 좌표 place의 part, 없으면 ""."""
        pick, place = cmd.get("pick"), cmd.get("place")
        if isinstance(pick, dict) and pick.get("part"):
            return str(pick["part"])
        if isinstance(place, dict) and "name" not in place and place.get("part"):
            return str(place["part"])
        return ""

    def _renew_foreign(self, now, calls):
        for held in (self._foreign, self._linger):
            for line, last in list(held.items()):
                if now - last >= HOLD_REPEAT_SEC - EPS:
                    held[line] = now
                    calls.append((line, self.arm, True))

    def _finish_job(self, ok, reason, calls):
        job, self._job = self._job, None
        if ok and not reason:
            reason = job.get("note", "")     # 성공했지만 알릴 말(남의 벨트 위 자리라 안전 높이에서 멈춤 등)
        after = job.get("roller_after")
        if after is not None:
            if ok:
                try:
                    cell_state.set_roller(after, "작업 %s" % job["id"], self.state_path)
                except OSError as exc:
                    reason = (reason + " " if reason else "") + "롤러 상태를 쓰지 못했다: %s" % exc
            else:
                reason = (reason or "작업 실패") + (". 롤러 위 원기둥 상태(roller_occupied)는 그대로 두었다."
                                                   " 원기둥이 어디 있는지 보고 arm_cmd.py <팔> roller full|empty로 고친다")
        if ok and job.get("queue_line"):
            try:
                cell_state.queue_push(job["queue_line"], job.get("item"), "작업 %s" % job["id"], self.state_path)
            except OSError as exc:
                reason = (reason + " " if reason else "") + "%s 순서 기록을 쓰지 못했다: %s" % (job["queue_line"], exc)
        self._done.append({"id": job["id"], "op": job["op"], "ok": ok, "reason": reason})
        if ok:
            # 성공이면 보낸 팔 이동이 모두 닿았다. 바로 놓는다.
            for line in self._foreign:
                calls.append((line, self.arm, False))
        else:
            # 실패면 보낸 팔 이동이 같은 줄의 벨트 이동 뒤에 아직 남았을 수 있다. 팔이 멎을 때까지 잡아 둔다.
            self._linger.update(self._foreign)
        self._foreign.clear()

    def _check_linger(self, now, calls):
        """실패한 작업이 잡았던 남의 벨트를 놓아도 되면 놓는다:
        Hold가 아니고, 자기 벨트의 거리 이동이 남지 않았고, 팔 좌표·관절이 1.5초 동안 그대로일 때.
        Hold·거리 이동·답 없음이 있던 동안은 팔이 줄에서 기다리는 중일 수 있어, 1.5초는 그것이 끝난 뒤부터 센다."""
        st = self._fresh(now)
        if (st is None or st["state"] == "Hold" or self._move_request is not None
                or (self._belt_end is not None and self._belt_dist)):
            self._blocked_at = now
            return
        if not self._linger or self._still_since is None:
            return
        quiet_from = max(self._still_since, self._blocked_at if self._blocked_at is not None else 0.0)
        if now - quiet_from < ARM_STILL_SEC - EPS:
            return
        for line in self._linger:
            calls.append((line, self.arm, False))
        self._linger.clear()

    def _step_job(self, now, held, calls):
        job = self._job
        try:
            self._advance_job(job, now, held, calls)
        except serial.SerialException:
            raise
        except Exception as exc:
            # 단계 자료가 틀린 것 같은 예상 못 한 오류다. 그 작업만 실패로 끝내고 컨트롤러(벨트)는 그대로 돈다.
            if job is not None and self._job is job:
                self._finish_job(False, "단계를 처리하지 못했다: %s %s" % (type(exc).__name__, exc), calls)

    def _advance_job(self, job, now, held, calls):
        while job is not None and self._job is job:
            cur = job["cur"]
            if cur is not None:
                res = self._check_step(cur, now, held)
                if res is None:
                    if job["stop"] and cur["kind"] != "motion":
                        self._finish_job(False, STOPPED, calls)
                    return
                if res is not True:
                    self._finish_job(False, STOPPED if job["stop"] else res, calls)
                    return
                job["cur"] = None
                job["i"] += 1
            if job["stop"] or job["i"] >= len(job["steps"]):
                self._finish_job(not job["stop"], STOPPED if job["stop"] else "", calls)
                return
            why = self._start_step(job, job["steps"][job["i"]], now, calls)
            if why is not None:
                self._finish_job(False, why, calls)
                return

    def _start_step(self, job, step, now, calls):
        """단계를 시작한다(보낼 것은 보낸다). 보내지 못하면 이유를 돌려준다."""
        kind = step[0]
        if kind == "hold":
            # 앞 작업이 실패해 잡아 둔 라인이면 이 작업이 이어받는다.
            self._linger.pop(step[1], None)
            self._foreign[step[1]] = now
            calls.append((step[1], self.arm, True))
            job["cur"] = {"kind": "hold", "line": step[1], "t0": now}
            return None
        if kind == "release":
            # 남의 벨트 위에 놓고 올라왔다. 작업 끝까지 기다리지 않고 그 벨트를 바로 놓아 준다(2026-12-16)
            if self._foreign.pop(step[1], None) is not None:
                calls.append((step[1], self.arm, False))
            job["cur"] = {"kind": "done"}
            return None
        if kind == "sleep":
            job["cur"] = {"kind": "sleep", "t0": now, "sec": float(step[1])}
            return None
        if kind == "note":
            job["note"] = str(step[1])
            job["cur"] = {"kind": "done"}
            return None
        if kind == "own_still":
            # 돌던 속도는 버린다(작업이 끝나면 라인이 다시 정한다). 보낸 조각은 끝까지 가고, D축이 멈춰야 선 것이다.
            self.value = 0
            if not self._holds:
                self._deferred = None
            job["cur"] = {"kind": "own_still", "t0": now,
                          "deadline": now + self._belt_left_sec() + OWN_STILL_WAIT_SEC}
            return None
        st = self._fresh(now)
        if st is None:
            return "팔이 답하지 않아 다음 단계를 보내지 않았다"
        state = st["state"]
        if kind == "resume":
            self._wire.resume()
            job["cur"] = {"kind": "resume", "t0": now}
            return None
        if kind == "home":
            if state == "Hold":
                return "Hold(일시 정지)라 원점 복귀를 보내지 않았다"
            self._wire.home()
            self._after_home()
            job["cur"] = {"kind": "home", "t0": now, "mark": self._log_n}
            return None
        if state in mb.BLOCKED:
            return "%s 상태라 다음 단계를 보내지 않았다" % state
        if kind == "pump":
            self._wire.pump(step[1])
            job["cur"] = {"kind": "done"}       # 앞 단계가 끝났으니 보내고 끝
            return None
        # 목표와 기한을 먼저 다 정한 뒤에 보낸다(계산이 틀리면 아무것도 나가지 않게).
        if kind == "move":
            _, pose, feed = step
            target = {k: float(pose[k]) for k in POSE_KEYS}
            here = st["pose"]
            dist = math.dist([here[k] for k in "xyz"], [target[k] for k in "xyz"])
            send = lambda: self._wire.move_to(target, feed)
            space = "pose"
        elif kind == "jog":
            _, dx, dy, dz, dc, feed = step
            target = dict(st["pose"])
            for k, d in (("x", dx), ("y", dy), ("z", dz), ("c", dc)):
                target[k] += d
            dist = math.sqrt(dx * dx + dy * dy + dz * dz)
            send = lambda: self._wire.jog(dx, dy, dz, dc, feed)
            space = "pose"
        elif kind == "jog_joint":
            _, joint, deg, feed = step
            target = dict(st["joints"])
            target["J%d" % joint] += deg
            dist = abs(deg)
            send = lambda: self._wire.jog_joint(joint, deg, feed)
            space = "joints"
        else:
            return "모르는 단계 %r" % (kind,)
        # 같은 줄에 먼저 쌓인 벨트 이동이 끝나야 팔이 출발하니 그 시간도 기한에 넣는다.
        expected = self._belt_left_sec() + dist / max(float(feed), 1.0) * 60.0
        cur = {"kind": "motion", "space": space, "target": target, "t0": now, "hits": 0,
               "deadline": now + expected + TIMEOUT_MARGIN_SEC, "mark": self._log_n}
        send()
        job["cur"] = cur
        self._motion_deadline = cur["deadline"]
        return None

    def _arrived(self, cur, st):
        t = cur["target"]
        if cur["space"] == "joints":
            return all(abs(_angle(st["joints"][k] - t[k])) <= ARRIVE_TOL + EPS for k in t)
        p = st["pose"]
        return (all(abs(p[k] - t[k]) <= ARRIVE_TOL + EPS for k in "xyz")
                and all(abs(_angle(p[k] - t[k])) <= ARRIVE_TOL + EPS for k in "abc"))

    def _error_since(self, mark):
        for n, line in reversed(self._log):
            if n > mark:
                return line
        return "컨트롤러 오류 줄 없음"

    def _check_step(self, cur, now, held):
        """끝났으면 True, 기다리면 None, 실패면 이유."""
        kind = cur["kind"]
        if kind == "done":
            return True
        if kind == "sleep":
            return True if now - cur["t0"] >= cur["sec"] - EPS else None
        if kind == "own_still":
            # 보낸 벨트 이동(조각·거리 이동)이 다 끝났으면 된다. 원래 서 있었으면 바로 지나간다.
            if (self.value == 0 and self._move_request is None and self._belt_end is None
                    and not self._home_requested and self._fresh(now) is not None):
                return True
            if now > cur["deadline"]:
                return "벨트가 서지 않아 팔을 움직이지 않았다"
            return None
        if kind == "hold":
            if held.get(cur["line"]):
                return True
            if now - cur["t0"] > HOLD_WAIT_SEC:
                return "벨트 %s을 세우지 못했다(그 라인의 노드가 떠 있는지 본다)" % cur["line"]
            return None
        # 보낸 뒤 0.4초 넘어 읽은 상태 줄만 "그 명령을 받은 뒤의 상태"로 믿는다.
        # 보내기 전 줄이나 답이 끊겨 남은 옛 줄의 Idle로 끝내거나 실패시키지 않는다.
        st = self._status
        late = st if st is not None and self._status_at >= cur["t0"] + REJECT_SEC - EPS else None
        if kind == "motion":
            if cur["hits"] >= ARRIVE_HITS:
                return True
            if late is not None and late["state"] == "Idle" and not self._arrived(cur, late):
                return "목표에 닿지 않았다: %s" % self._error_since(cur["mark"])
            if late is not None and late["state"] in STOP_STATES:
                # 일시 정지나 알람이다. 기한까지 기다리지 않고 그 상태를 이유로 바로 실패시킨다.
                return "이동 중 %s 상태가 됐다: %s" % (late["state"], self._error_since(cur["mark"]))
            # 시간으로 자르지 않는다. 롤러 쪽에서 바구니 쪽으로 크게 도는 이동은 명령한 속도보다 느려 "거리 ÷ 속도 + 5초"를
            # 넘겨 실패했다(2026-12-15). 팔이 움직이는 동안은 기다리고, 멈춘 채 안 닿거나 답이 끊길 때만 실패시킨다.
            seen = cur["t0"] if self._status is None else max(cur["t0"], self._status_at)
            if now - seen > STALL_SEC:
                return "팔이 %.0f초 동안 상태를 알리지 않았다" % STALL_SEC
            still = max(cur["t0"], self._still_since if self._still_since is not None else cur["t0"])
            if late is not None and self._belt_end is None and now - still > STALL_SEC:
                return "팔이 %.0f초 동안 움직이지 않았다(목표에 닿지 않음): %s" % (STALL_SEC, self._error_since(cur["mark"]))
            return None
        if kind == "home":
            if late is not None and late["state"] == "Idle":
                return True
            if late is not None and late["state"] in STOP_STATES:
                return "원점 복귀를 보냈는데 %s 상태다: %s" % (late["state"], self._error_since(cur["mark"]))
            if now - cur["t0"] > HOME_TIMEOUT_SEC:
                return "원점 복귀가 %d초 안에 끝나지 않았다" % HOME_TIMEOUT_SEC
            return None
        if kind == "resume":
            if st is not None and self._status_at > cur["t0"] + EPS and st["state"] != "Hold":
                return True
            if now - cur["t0"] > RESUME_SEC:
                return "풀리지 않았다"
            return None
        return "모르는 단계 %r" % (kind,)
