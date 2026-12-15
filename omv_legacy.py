# 펌웨어 4.4.x 이하 OpenMV와 USB로 말한다. 옛 IDE 디버그 프로토콜이다.
# openmv 패키지(1.0.7)는 새 프로토콜만 알아서 H7 4.4.2에 붙지 못한다.
# 명령은 openmv/openmv v4.4.2의 tools/pyopenmv.py(MIT)를 따른다.
# 그 파일은 스크립트 길이를 글자 수로 보내 한글 주석이 있으면 틀어진다. 여기서는 바이트 수로 보낸다.
#
# 쓰는 쪽은 openmv.Camera와 같은 이름을 부른다.
#   connect() stop() exec(script) streaming(on) read_stdout() read_frame() disconnect()

import codecs
import struct
import time

import cv2
import numpy as np
import serial

CMD = 0x30
FW_VERSION = 0x80
FRAME_SIZE = 0x81
FRAME_DUMP = 0x82
SCRIPT_EXEC = 0x05
SCRIPT_STOP = 0x06
SCRIPT_RUNNING = 0x87
FB_ENABLE = 0x0D
TX_BUF_LEN = 0x8E
TX_BUF = 0x8F

# 답의 길이 자리를 믿기 전에 보는 상한. 보드는 요청받은 길이를 다 보낼 때까지 멈추지 않는다(다른 명령도 끊지 못함).
# 2026-12-15 셀을 Ctrl+C로 닫다가 cam1 노드가 출력을 읽던 중 끊겨, 남은 글자("\n벨…")를 출력 길이(약 28억)로 읽고
# 그만큼 요청했다. 보드가 1초에 87만 바이트씩 쉬지 않고 보내 다음 셀과 촬영 도구가 모두 첫 응답부터 어긋났다.
# 글자에는 0 바이트가 없어 길이 자리에 들어오면 1억을 넘으니, 상한은 보드 버퍼보다 넉넉히 잡아도 걸러진다.
STDOUT_MAX = 1 << 20    # 출력 버퍼 길이(보드 버퍼는 수 KB)
FRAME_MAX = 4 << 20     # 화면 한 장(날 화소나 JPEG) 바이트
FRAME_SIDE_MAX = 4096   # 화면 가로·세로 px
QUIET_SEC = 0.1         # 남은 답을 버릴 때 이만큼 아무것도 안 오면 다 받은 것
STUCK_SEC = 1.0         # 이만큼 넘게 쉬지 않고 오면 보드가 엉뚱한 길이를 보내는 중인 것


class CameraStuck(IOError):
    """보드가 요청 없이 데이터를 계속 보낸다. 카메라 USB를 다시 꽂아야 풀린다."""


def read_fw_version(port, timeout=1.0, tries=3):
    """옛 프로토콜로 펌웨어 버전을 묻는다. 답이 없거나 말이 안 되면 None이다.
    포트를 열 수 없으면(IDE가 잡고 있는 등) SerialException을 그대로 낸다."""
    for _ in range(tries):
        with serial.Serial(port, 921600, timeout=timeout, exclusive=True) as s:
            s.reset_input_buffer()
            s.write(struct.pack("<BBI", CMD, FW_VERSION, 12))
            data = s.read(12)
        if len(data) != 12:
            return None
        version = struct.unpack("<III", data)
        # 앞서 돌던 스크립트의 출력이 섞이면 터무니없는 수가 온다. 그때는 다시 묻는다.
        if all(v < 100 for v in version):
            return version
        time.sleep(0.2)
    return None


class LegacyCamera:
    def __init__(self, port, timeout=1.0):
        self.port = port
        self.timeout = timeout
        self.serial = None
        self.stuck_sec = STUCK_SEC
        self._decoder = codecs.getincrementaldecoder("utf-8")("ignore")

    def connect(self):
        self.serial = serial.Serial(self.port, 921600, timeout=self.timeout, exclusive=True)
        self.serial.reset_input_buffer()
        # 앞 프로그램이 다 읽지 못한 답은 포트를 연 뒤에도 들어온다(보드 쪽에 남아 있던 것). 받아 버린다.
        self._drain()

    def _drain(self):
        """들어오는 바이트를 조용해질 때까지 받아 버리고 그 수를 돌려준다. 쉬지 않고 계속 오면 CameraStuck."""
        old = self.serial.timeout
        self.serial.timeout = QUIET_SEC
        total = 0
        start = time.time()
        try:
            while True:
                chunk = self.serial.read(65536)
                if not chunk:
                    return total
                total += len(chunk)
                if time.time() - start > self.stuck_sec:
                    raise CameraStuck(
                        "카메라 %s가 요청 없이 데이터를 계속 보낸다(%.1f초에 %d바이트). 앞 프로그램이 엉뚱한 길이를 "
                        "요청해 보드가 그만큼 다 보낼 때까지 멈추지 않는다. 카메라 USB를 뽑았다 다시 꽂는다"
                        % (self.port, time.time() - start, total))
        finally:
            self.serial.timeout = old

    def _resync(self, what):
        """답의 길이 자리가 말이 안 된다. 앞 답이 섞인 것이니 그 길이를 요청하지 않고, 남은 답을 버린 뒤 IOError."""
        dropped = self._drain()
        raise IOError("카메라 응답이 어긋났다(%s). 남은 답 %d바이트를 버렸다" % (what, dropped))

    def disconnect(self):
        if self.serial is not None:
            self.serial.close()
            self.serial = None

    def _command(self, op, length, payload=b""):
        # 머리 6바이트와 데이터는 따로 보낸다. 한 묶음으로 가면 펌웨어가 머리를 못 가른다.
        self.serial.write(struct.pack("<BBI", CMD, op, length))
        self.serial.flush()
        if payload:
            self.serial.write(payload)

    def _read_exact(self, n):
        data = self.serial.read(n)
        if len(data) != n:
            # 답이 덜 오면 다음 명령과 섞이지 않게 남은 것을 버린다.
            self.serial.reset_input_buffer()
            raise IOError("카메라 응답이 %d/%d 바이트에서 끊겼다" % (len(data), n))
        return data

    def script_running(self):
        self._command(SCRIPT_RUNNING, 4)
        return bool(struct.unpack("<I", self._read_exact(4))[0])

    def stop(self, timeout=4.0):
        # 4.4.2는 스크립트가 도는 중에 받은 새 스크립트를 버리면서도 받는 중 상태에 머문다.
        # 그 뒤 명령을 모두 스크립트로 삼켜 응답이 끊기니, 정말 멈출 때까지 기다린다.
        # 정지 명령이 한 번에 먹지 않을 때가 있어 0.5초마다 다시 보낸다.
        deadline = time.time() + timeout
        next_stop = 0.0
        while True:
            if time.time() >= next_stop:
                self._command(SCRIPT_STOP, 0)
                next_stop = time.time() + 0.5
            time.sleep(0.1)
            # 스크립트는 매 프레임 print한다. 출력 버퍼가 차면 보드가 print에서 막혀 정지를 못 받으니 비운다.
            # 앞 프로그램이 남긴 답이 섞여 어긋나면 남은 답을 버렸으니 다시 묻는다. 멈추지 않고 보내는 보드는 그대로 알린다.
            try:
                self.read_stdout()
                running = self.script_running()
            except CameraStuck:
                raise
            except IOError:
                running = True
            if not running:
                break
            if time.time() > deadline:
                raise IOError("카메라 스크립트가 %.0f초 안에 멈추지 않았다" % timeout)
        self.serial.reset_input_buffer()

    def exec(self, script):
        if self.script_running():
            raise IOError("스크립트가 도는 중에는 새 스크립트를 올리지 않는다")
        data = script.encode("utf-8")
        self._command(SCRIPT_EXEC, len(data), data)

    def streaming(self, enable):
        self._command(FB_ENABLE, 4, struct.pack("<I", 1 if enable else 0))

    def read_stdout(self):
        self._command(TX_BUF_LEN, 4)
        size = struct.unpack("<I", self._read_exact(4))[0]
        if not size:
            return ""
        if size > STDOUT_MAX:
            self._resync("출력 길이 %d" % size)
        self._command(TX_BUF, size)
        # 한글 한 글자(3바이트)가 두 번에 나뉘어 올 수 있어 이어지는 디코더로 푼다.
        return self._decoder.decode(self._read_exact(size))

    def read_frame(self):
        """IDE 화면에 가는 프레임을 RGB888로 돌려준다. 아직 없으면 None이다."""
        self._command(FRAME_SIZE, 12)
        width, height, bpp = struct.unpack("<III", self._read_exact(12))
        if not width:
            return None
        # bpp가 2보다 크면 JPEG 바이트 수다. IDE용 프레임은 보드가 JPEG로 줄여 둔다.
        size = bpp if bpp > 2 else width * height * bpp
        if width > FRAME_SIDE_MAX or height > FRAME_SIDE_MAX or not 0 < size <= FRAME_MAX:
            self._resync("화면 %d×%d, %d" % (width, height, bpp))
        self._command(FRAME_DUMP, size)
        raw = self._read_exact(size)
        if bpp > 2:
            bgr = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
            if bgr is None:
                return None
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        elif bpp == 2:
            px = np.frombuffer(raw, ">u2")
            r = ((px >> 11) & 0x1F) * 255 // 31
            g = ((px >> 5) & 0x3F) * 255 // 63
            b = (px & 0x1F) * 255 // 31
            rgb = np.stack([r, g, b], axis=-1).astype(np.uint8)
        else:
            rgb = np.repeat(np.frombuffer(raw, np.uint8)[:, None], 3, axis=1)
        rgb = rgb.reshape(height, width, 3)
        return {"width": width, "height": height, "data": rgb.tobytes()}
