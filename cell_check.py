#!/usr/bin/env python3
# cell.sh가 띄우기 전에 하는 점검이다. 고른 라인의 컨트롤러·카메라가 꽂혀 있는지, 다른 프로그램이 그 포트를 쥐고 있지 않은지 본다.
# 포트를 열지 않는다. 꽂혀 있는지는 경로가 있는지로, 쥐고 있는지는 /proc/<pid>/fd 링크가 그 장치의 실제 경로를
# 가리키는 프로세스로 본다.
#
#   python3 cell_check.py lines:=line1,line2
# 문제가 없으면 "점검 통과"를 찍고 0, 있으면 문제마다 한 줄 찍고 1로 끝난다.

import os
import sys

import devices

CMD_CHARS = 80


def holders(dev, proc_root="/proc"):
    """dev의 실제 경로를 연 프로세스의 (pid, 명령줄 앞 80자). 읽을 수 없는 pid는 건너뛴다."""
    target = os.path.realpath(dev)
    found = []
    try:
        names = sorted(os.listdir(proc_root), key=lambda n: (not n.isdigit(), int(n) if n.isdigit() else 0, n))
    except OSError:
        return found
    for name in names:
        if not name.isdigit():
            continue
        fd_dir = os.path.join(proc_root, name, "fd")
        try:
            fds = os.listdir(fd_dir)
        except OSError:
            continue        # 다른 사용자의 프로세스거나 이미 끝났다
        for fd in fds:
            try:
                link = os.readlink(os.path.join(fd_dir, fd))
            except OSError:
                continue
            if link == target:
                found.append((int(name), _cmdline(proc_root, name)))
                break
    return found


def _cmdline(proc_root, name):
    try:
        with open(os.path.join(proc_root, name, "cmdline"), "rb") as f:
            raw = f.read()
    except OSError:
        return ""
    return raw.replace(b"\0", b" ").decode("utf-8", "replace").strip()[:CMD_CHARS]


def check(lines, proc_root="/proc", cfg=None):
    """문제마다 한 줄. 없으면 빈 목록이다."""
    cfg = cfg or devices.load()
    problems = []
    seen = {}       # 컨트롤러 이름 → 그것을 쓰는 첫 라인
    for name in lines:
        try:
            line = devices.line(name, cfg)
        except devices.DeviceError as exc:
            problems.append(str(exc))
            continue
        ctrl = line.get("controller", "")
        if ctrl in seen:
            problems.append("%s와 %s가 같은 컨트롤러(%s)를 쓴다. 컨트롤러 하나는 라인 하나만 맡는다" % (seen[ctrl], name, ctrl))
        else:
            seen[ctrl] = name
        for kind, key in (("controller", "controller"), ("camera", "camera")):
            label = line.get(key, "")
            try:
                port = devices.resolve(kind, label, cfg)
            except devices.DeviceError as exc:
                problems.append(str(exc))
                continue
            if not os.path.exists(port):
                # 경로를 적어 둔 장치는 resolve가 있는지 보지 않는다. 열어 보지 않고 경로만 본다.
                problems.append("%s(%s)이 꽂혀 있지 않다" % (label, port))
                continue
            for pid, cmd in holders(port, proc_root):
                problems.append("%s을 pid %d %s이(가) 쓰고 있다. 끈다" % (label, pid, cmd))
    return problems


def main(argv):
    lines = ["line1"]
    for arg in argv:
        if arg.startswith("lines:="):
            lines = [s for s in arg[len("lines:="):].split(",") if s]
    problems = check(lines)
    for p in problems:
        print(p)
    if problems:
        return 1
    print("점검 통과")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
