#!/usr/bin/env python3
# 카메라 스크립트(OpenMV)의 상수를 카메라마다 config/camera.json에서 바꿔 넣고 올린다.
# 같은 찾기 스크립트(camera-obj.py, camera-color.py)를 cam1(아래 벨트)과 cam2(위 벨트)가 같이 쓰는데,
# 높이와 조명이 달라 게인·밝기 기준이 다르다.
# 스크립트 파일을 카메라마다 고치지 않고, 올리기 직전에 "이름 = 값" 줄만 바꾼다. 나머지 코드는 그대로다.
#
#   python3 camera_params.py                       # 카메라·스크립트마다 바꿔 넣을 값을 보인다
#   python3 camera_params.py cam2 camera-obj.py    # 그 짝의 값만
#
# config/camera.json
#   mains_hz          전원 주파수. 형광등은 그 두 배로 깜빡인다(60 Hz → 120번/초, 주기 8.333 ms)
#   scripts.<파일>.defaults   모든 카메라에 넣을 값
#   scripts.<파일>.<카메라>   그 카메라에만 넣을 값(defaults 위에 덮는다)
#   값의 이름은 스크립트의 상수 이름이다. 스크립트에 그 이름의 줄이 없으면 올리지 않고 멈춘다(오타 막기).
#   EXPOSURE_PERIODS는 상수가 아니라 노출을 형광등 주기 몇 개로 할지다. EXPOSURE_US로 바꿔 넣는다(1 → 8333).
#   EXPOSURE_US를 직접 주면 주기의 정수배가 아닐 때 알린다(장마다 밝기가 흔들린다).
#
# 노출과 밝기에 관한 정리(2026-12-10)
#   - 노출은 형광등 주기의 정수배로 묶는다. 5000 µs에서는 덩어리 크기·모양 값이 장마다 14~22% 흔들렸고, 8333 µs에서는 1~4%였다.
#   - 밝기는 센서 게인으로 맞춘다. 게인은 깜빡임과 상관없다. 찾기 스크립트의 AUTO_GAIN이 노랑이 잘리면 내리고,
#     어두운 부품이 기준에 겨우 걸리면 올린다. camera-ros.py의 노출 조절에서 보라 전용 규칙은 뺐다(보라 블럭을 쓰지 않음).
#   - 게인은 게인 → 노출 → 게인 순서로 넣어야 들어간다. 처음 게인을 고정하면 노출이 자동 값(7600 µs)으로,
#     노출을 고정하면 게인이 0 dB로 돌아간다. 수동 게인 상한은 18.3 dB, 채널 게인은 먹히지 않는다.
#   - 찾기와 링 반사 검사를 8333 µs·0 dB 한 설정으로 한다. 깜빡임 없이 가장 어두운 설정이고, 그래서 AUTO_GAIN은 끈다.
#     반사는 노랑·빨강에서 확인했고, 파랑·초록은 반사가 150~213이라 ring_unwrap.py의 고정 기준 200으로는 띠가 거의 안 잡힌다
#     (docs/superpowers/specs/2026-12-10-camera-exposure-design.md).

import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CONFIG = ROOT / "config" / "camera.json"


def load(path=None):
    path = Path(path) if path else CONFIG
    if not path.exists():
        return {"mains_hz": 60, "scripts": {}}
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def flicker_period_us(mains_hz):
    """형광등 한 번 깜빡이는 시간(µs). 전원 주파수의 두 배로 깜빡인다."""
    return 1e6 / (2.0 * float(mains_hz))


def exposure_note(us, mains_hz=60):
    """노출(µs)이 형광등 주기의 정수배가 아니면 알릴 말, 맞으면 None."""
    period = flicker_period_us(mains_hz)
    k = us / period
    if abs(k - round(k)) > 0.02 or round(k) < 1:
        return "EXPOSURE_US %d는 형광등 주기(%.0f µs)의 정수배가 아니다. 장마다 밝기가 흔들린다" % (us, period)
    return None


def values(camera, script, cfg=None):
    """그 카메라·스크립트에 넣을 {상수 이름: 값}과 알릴 말 목록."""
    cfg = cfg if cfg is not None else load()
    table = cfg.get("scripts", {}).get(Path(script).name, {})
    out = dict(table.get("defaults", {}))
    if camera:
        out.update(table.get(camera, {}))
    notes = []
    period = flicker_period_us(cfg.get("mains_hz", 60))
    if "EXPOSURE_PERIODS" in out:
        k = out.pop("EXPOSURE_PERIODS")
        if not isinstance(k, int) or k < 1:
            raise ValueError("EXPOSURE_PERIODS는 1 이상의 정수다: %r" % (k,))
        out["EXPOSURE_US"] = int(round(k * period))
    elif "EXPOSURE_US" in out:
        note = exposure_note(out["EXPOSURE_US"], cfg.get("mains_hz", 60))
        if note:
            notes.append(note)
    return out, notes


def literal(value):
    """보드 스크립트에 쓸 파이썬 값 글. 참·거짓·숫자·글·튜플(목록은 튜플로)만 받는다."""
    if isinstance(value, bool) or value is None:
        return repr(value)
    if isinstance(value, (int, float, str)):
        return repr(value)
    if isinstance(value, (list, tuple)):
        return "(%s%s)" % (", ".join(literal(v) for v in value), "," if len(value) == 1 else "")
    raise ValueError("넣을 수 없는 값: %r" % (value,))


def apply(text, vals):
    """스크립트 글의 맨 앞 칸 "이름 = …" 줄을 값으로 바꾼다. 줄 끝의 주석은 남긴다. 그 줄이 없으면 ValueError."""
    for name, value in vals.items():
        pattern = re.compile(r"^(%s = )([^#\n]*?)(\s*#.*)?$" % re.escape(name), re.M)
        found = pattern.findall(text)
        if len(found) != 1:
            raise ValueError("스크립트에 '%s = …' 줄이 %d개다(1개여야 한다)" % (name, len(found)))
        text = pattern.sub(lambda m: m.group(1) + literal(value) + (m.group(3) or ""), text, count=1)
    return text


def prepare(script, camera=None, cfg=None):
    """올릴 스크립트 글(주석 뺀 것)과 알릴 말 목록. 바꿔 넣은 값도 알릴 말에 넣는다."""
    from board_script import strip_comments
    path = Path(script)
    vals, notes = values(camera, path.name, cfg)
    text = apply(path.read_text(encoding="utf-8"), vals) if vals else path.read_text(encoding="utf-8")
    if vals:
        notes.insert(0, "%s(%s)에 넣는 값: %s" % (path.name, camera or "카메라 모름",
                                                ", ".join("%s=%s" % (k, literal(v)) for k, v in vals.items())))
    return strip_comments(text), notes


def camera_name(port_value):
    """포트 인자(장치 이름 cam1, 경로, auto)에서 카메라 이름. 경로·auto면 None이다."""
    value = str(port_value or "")
    return value if re.fullmatch(r"cam\d+", value) else None


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    cfg = load()
    print("전원 %g Hz → 형광등 주기 %.0f µs" % (cfg.get("mains_hz", 60), flicker_period_us(cfg.get("mains_hz", 60))))
    for script, table in cfg.get("scripts", {}).items():
        if len(argv) > 1 and Path(argv[1]).name != script:
            continue
        cams = [c for c in table if c != "defaults"] or [None]
        if argv:
            cams = [argv[0]]
        for cam in cams:
            vals, notes = values(cam, script, cfg)
            print("%s / %s: %s" % (script, cam or "기본", ", ".join("%s=%s" % (k, literal(v)) for k, v in vals.items()) or "-"))
            for n in notes:
                print("  " + n)
    return 0


if __name__ == "__main__":
    sys.exit(main())
