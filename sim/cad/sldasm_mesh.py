#!/usr/bin/env python3
# SolidWorks 조립 파일(.SLDASM, 2015 이후 형식)에 저장된 화면용 면 분할을 부품마다 STL로 꺼낸다.
#
#   python3 sim/cad/sldasm_mesh.py ~/Downloads/Muffler_Roller_Station.SLDASM sim/models/roller_station/meshes
#
# 진짜 CAD 형상(B-rep)은 부품 파일(.SLDPRT) 안의 Parasolid 데이터라 SolidWorks 없이는 STEP으로 못 바꾼다.
# 대신 조립 파일에는 SolidWorks가 화면에 그리려고 저장한 삼각형이 부품마다 들어 있어서, 그것을 꺼낸다.
# 곡면은 삼각형으로 근사돼 있다(원기둥 지름 15 mm가 약 0.1 mm 안쪽으로 깎인 정도). 시뮬레이션 보기용으로 충분하다.
#
# 내보내는 것
#   <부품 인스턴스 이름>.stl   조립 좌표계(m)로 옮긴 메시. 예: Roller_ver2-1.stl, Roller_ver2-2.stl
#   components.json            인스턴스마다 부품 이름, 4×4 변환, 범위(m)
#
# 파일 구조(이 도구가 읽는 만큼만)
#   구역: 표식 14 00 06 00 08 00, 해시 4, 모름 4, 압축 크기 4, 원래 크기 4, 이름 길이 4, 이름(바이트마다 니블을 바꿈),
#         raw deflate 데이터
#   swXmlContents/COMPINSTANCETREE  부품 인스턴스, 부품 파일, swTransform(행 벡터 방식 4×4: p' = p·R + t)
#   FaceTessellations/Directory     인스턴스 이름과 8바이트 몸체 id. 같은 부품의 두 번째 인스턴스는 첫 번째 id를 가리킨다
#   FaceTessellations/000-000-001   몸체마다 [번호 4][id 8]로 시작하고, 면마다 블록 [원소 크기, 종류, 2, 개수]가 이어진다
#                                   (4, 8, 2, k) 삼각형 띠 길이 k개 → (12, 100, 2, N) 점 N개 → (12, 100, 2, N) 법선 N개
#   점은 부품 좌표계(m)이고, 띠는 짝수 번째 삼각형과 홀수 번째 삼각형의 감김이 반대다.

import argparse
import json
import re
import struct
import sys
import xml.etree.ElementTree as ET
import zlib
from pathlib import Path

import numpy as np

MARK = b"\x14\x00\x06\x00\x08\x00"


def sections(data):
    """(이름, 풀린 내용) 목록. 데이터 안에서 우연히 표식이 나온 가짜 구역은 크기가 안 맞아 버린다."""
    out = {}
    i = 0
    while True:
        i = data.find(MARK, i)
        if i < 0:
            return out
        _hash, _unknown, csize, usize, nlen = struct.unpack("<5I", data[i + 6:i + 26])
        if nlen > 512 or csize > len(data):
            i += 6
            continue
        name = bytes(((b << 4) | (b >> 4)) & 0xFF for b in data[i + 26:i + 26 + nlen]).decode("latin-1")
        start = i + 26 + nlen
        raw = data[start:start + csize]
        try:
            body = zlib.decompress(raw, -15) if csize != usize else raw
        except zlib.error:
            i += 6
            continue
        if len(body) != usize:
            i += 6
            continue
        out.setdefault(name, body)
        i = start + max(csize, 1)


def components(tree_xml):
    """인스턴스 이름 → (부품 이름, 4×4 행 벡터 변환)."""
    root = ET.fromstring(tree_xml)
    ns = {"sw": root.tag.split("}")[0].strip("{")}
    out = {}
    for ref in root.iter("{%s}swReference" % ns["sw"]):
        name = "%s-%s" % (ref.get("swComponentName"), ref.get("swReferenceNumber"))
        m = np.array([float(v) for v in ref.get("swTransform").split()]).reshape(4, 4)
        out[name] = (ref.get("swName"), m)
    return out


def utf16_strings(blob):
    """Directory 안의 문자열(ff fe ff + 길이 1바이트 + UTF-16)과 그 표식 자리."""
    out = []
    for m in re.finditer(rb"\xff\xfe\xff(.)", blob, re.S):
        n = m.group(1)[0]
        s = m.end()
        out.append((blob[s:s + 2 * n].decode("utf-16-le", "replace"), m.start()))
    return out


def body_ids(directory, stream):
    """인스턴스 이름 → 면 분할 구역 안에서 그 몸체가 시작하는 자리.

    Directory는 인스턴스마다 [이름@조립][…][몸체 id 8][구역 이름]이다. 같은 부품의 두 번째 인스턴스는
    구역 이름이 비어 있고 [몸체 id 8][인스턴스 id 8][빈 문자열] 꼴이라 16바이트 앞을 본다.
    구역 안에서 몸체는 [작은 번호 4][몸체 id 8]로 시작한다."""
    out = {}
    strings = utf16_strings(directory)
    for (text, _), (nxt, mark) in zip(strings, strings[1:]):
        if "@" not in text:
            continue
        bid = directory[mark - 8:mark] if nxt else directory[mark - 16:mark - 8]
        at = stream.find(bid)
        while at >= 0 and not (at >= 4 and 0 <= struct.unpack("<i", stream[at - 4:at])[0] < 10000):
            at = stream.find(bid, at + 1)
        if at >= 4:
            out[text.split("@")[0]] = at - 4
    return out


def faces(stream, start, stop):
    """stream[start:stop] 안의 면들을 (점, 삼각형 번호) 목록으로."""
    I = lambda o: struct.unpack("<i", stream[o:o + 4])[0]
    out = []
    o = start
    while o + 16 < stop:
        if I(o) == 4 and I(o + 4) == 8 and I(o + 8) == 2:
            k = I(o + 12)
            p = o + 16 + 4 * k
            if 0 < k < 100000 and p + 16 < stop:
                strips = struct.unpack("<%di" % k, stream[o + 16:p])
                n = sum(strips)
                if min(strips) >= 3 and (I(p), I(p + 4), I(p + 8), I(p + 12)) == (12, 100, 2, n):
                    pts = np.frombuffer(stream, "<f4", 3 * n, p + 16).reshape(n, 3).astype(float)
                    tris = []
                    s = 0
                    for length in strips:
                        for j in range(length - 2):
                            a, b, c = s + j, s + j + 1, s + j + 2
                            tris.append((a, b, c) if j % 2 == 0 else (b, a, c))
                        s += length
                    out.append((pts, np.array(tris)))
                    o = p + 16 + 12 * n
                    continue
        # 면 사이에 길이가 4의 배수가 아닌 블록이 끼어 있어 정렬이 바뀐다. 한 바이트씩 본다.
        o += 1
    return out


def write_stl(path, pts, tris, name):
    v = pts[tris]
    nrm = np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0])
    nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(tris), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"], rec["v"] = nrm, v
    with open(path, "wb") as f:
        f.write(name.encode("ascii", "replace")[:80].ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        f.write(rec.tobytes())


def main():
    ap = argparse.ArgumentParser(description="SLDASM에 저장된 면 분할을 부품별 STL(조립 좌표계, m)로 꺼낸다")
    ap.add_argument("sldasm")
    ap.add_argument("out")
    args = ap.parse_args()

    secs = sections(Path(args.sldasm).read_bytes())
    need = ["swXmlContents/COMPINSTANCETREE", "FaceTessellations/Directory"]
    streams = sorted(k for k in secs if k.startswith("FaceTessellations/") and k != "FaceTessellations/Directory")
    if any(k not in secs for k in need) or not streams:
        sys.exit("면 분할이나 부품 목록이 없다. SolidWorks 2015 이후 조립 파일인지 본다")
    if len(streams) > 1:
        sys.exit("면 분할 구역이 여럿이다(%s). 이 도구는 하나일 때만 읽는다" % ", ".join(streams))
    stream = secs[streams[0]]
    comps = components(secs["swXmlContents/COMPINSTANCETREE"].decode("utf-8"))
    starts = body_ids(secs["FaceTessellations/Directory"], stream)

    order = sorted(set(starts.values()))
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    table = {}
    for name, (part, m) in comps.items():
        if name not in starts:
            print("면 분할이 없어 건너뛴다:", name, file=sys.stderr)
            continue
        s = starts[name]
        e = next((x for x in order if x > s), len(stream))
        fs = faces(stream, s, e)
        pts = np.concatenate([p for p, _ in fs])
        offs = np.cumsum([0] + [len(p) for p, _ in fs[:-1]])
        tris = np.concatenate([t + k for (_, t), k in zip(fs, offs)])
        world = pts @ m[:3, :3] + m[3, :3]
        write_stl(out / ("%s.stl" % name), world, tris, name)
        table[name] = {"part": part, "transform": m.tolist(), "faces": len(fs), "triangles": int(len(tris)),
                       "min": world.min(0).round(6).tolist(), "max": world.max(0).round(6).tolist()}
        print("%-22s 면 %3d  삼각형 %5d  범위 mm %s ~ %s" % (
            name, len(fs), len(tris), np.round(world.min(0) * 1000, 2), np.round(world.max(0) * 1000, 2)))
    (out / "components.json").write_text(json.dumps(table, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
