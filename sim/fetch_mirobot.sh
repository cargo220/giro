#!/usr/bin/env bash
# WLKATA 공식 Mirobot 3D 메시를 받는다. 시뮬레이션을 처음 돌리기 전에 한 번 실행한다.
# 원본은 github.com/wlkata/Wlkata_Mirobot_Ros2 (Apache-2.0)이고, 아래 커밋으로 고정한다.
# 메시는 약 9 MB라 git에 넣지 않고 sim/mirobot/meshes/에 받는다. 원본 라이선스도 같이 받는다.
#
#   ./sim/fetch_mirobot.sh

set -eu

COMMIT=c0a7ad4e43f4f5e2633d298cbdd847b890f15008
BASE="https://raw.githubusercontent.com/wlkata/Wlkata_Mirobot_Ros2/$COMMIT/wlkata_mirobot_description"
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/mirobot"

# 받은 파일이 끝까지 왔는지 크기로 본다. 크기는 위 커밋의 저장소 목록 값이다.
declare -A SIZE=(
    [base_link]=3169584 [link1]=742684 [link2]=398684 [link3]=814884
    [link4]=800684 [link5]=253384 [link6]=3043184
)

mkdir -p "$DIR/meshes"
for part in base_link link1 link2 link3 link4 link5 link6; do
    out="$DIR/meshes/$part.STL"
    if [ -f "$out" ] && [ "$(stat -c %s "$out")" = "${SIZE[$part]}" ]; then
        echo "있음  $part.STL"
        continue
    fi
    curl -fsSL -o "$out" "$BASE/meshes/$part.STL"
    got=$(stat -c %s "$out")
    if [ "$got" != "${SIZE[$part]}" ]; then
        echo "크기가 다르다: $part.STL $got (기대 ${SIZE[$part]})" >&2
        exit 1
    fi
    echo "받음  $part.STL ($got 바이트)"
done
curl -fsSL -o "$DIR/LICENSE" "$BASE/LICENSE"
echo "끝: $DIR"
