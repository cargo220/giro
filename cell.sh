#!/usr/bin/env bash
# 셀(벨트·카메라·팔)을 tmux 한 창에서 띄운다. 띄우기 전에 cell_check.py로 점검하고, 걸리면 창을 만들지 않고 1로 끝난다.
#   위 칸       ros2 launch launch/giro_cell.launch.py <인자>  (런치 로그)
#   아래 왼쪽   라인마다 벨트 키보드(conveyor_teleop.py). 그 라인 namespace로 간다
#   아래 오른쪽 팔마다 조종 칸(arm_teleop.py --ros --arm armN --only). 컨트롤러 노드를 거친다
# 넘긴 인자는 그대로 ros2 launch로 간다. lines:=가 없으면 line1, detect:=가 없으면 color(색 찾기)다.
#
#   ./cell.sh
#   ./cell.sh lines:=line1,line2
#   ./cell.sh lines:=line1,line2 auto:=true image_view:=false
#   ./cell.sh lines:=line1,line2 inspect:=true    # 롤러 검사 사진(inspect_record.py)도 같이 모은다
# 팔 칸은 라인의 컨트롤러에 붙은 팔마다 하나다. 팔이 없는 라인은 팔 칸이 없다.
# 벨트 칸에서 q를 누르면 런치 칸에 Ctrl+C를 보내고 5초 뒤(닫으며 남의 벨트 잡기를 풀기까지 3.1초쯤 걸린다) 세션을 닫는다. 런치가 스스로 끝나면 엔터를 누른 뒤 닫는다.
# 팔 칸에서 q를 누르면 그 칸만 닫힌다. 칸은 마우스로 눌러 고른다(이 세션만 마우스를 켠다).
# 이미 같은 세션이 있으면 그 세션으로 붙는다.

set -eu

SESSION=giro_cell
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_SETUP=/opt/ros/humble/setup.bash

lines=line1
launch_args=""
speed=40
for arg in "$@"; do
    case "$arg" in
        lines:=*) lines="${arg#lines:=}" ;;
        speed:=*) speed="${arg#speed:=}" ;;
    esac
    launch_args+=" $(printf '%q' "$arg")"
done
# detect:=를 주지 않으면 색 찾기로 띄운다. 부품 지문·sort loop·판정이 모두 색 찾기(camera-color.py) 기준이다.
# 2026-12-16: detect 없이 띄워 블럭 찾기(camera-ros.py)로 떴고, 모양 값이 없어 sort loop가 부품을 하나도 알아보지 못했다.
case " $* " in
    *" detect:="*) ;;
    *) launch_args+=" detect:=color"; echo "detect:=가 없어 색 찾기(detect:=color)로 띄운다. 블럭 찾기는 detect:=block" ;;
esac

# tmux는 이름 앞부분만 맞아도 그 세션을 찾는다. "="를 붙여 이름이 똑같은 세션만 찾는다.
if tmux has-session -t "=$SESSION" 2>/dev/null; then
    exec tmux attach -t "=$SESSION"
fi

# 점검이 먼저다. 장치가 없거나 다른 프로그램이 포트를 쥐고 있으면 창을 만들지 않는다.
(cd "$ROOT" && python3 cell_check.py "lines:=$lines") || exit 1

# 라인마다 "라인|namespace|팔" 한 줄. 팔은 그 라인 컨트롤러에 붙은 팔이고, 없으면 비운다.
plan=$(cd "$ROOT" && python3 -c '
import sys, devices, mirobot
cfg, arms = devices.load(), mirobot.load_config()
for name in sys.argv[1].split(","):
    if not name:
        continue
    line = devices.line(name, cfg)
    print("%s|%s|%s" % (name, line.get("namespace", ""), mirobot.arm_for_controller(arms, line.get("controller")) or ""))
' "$lines")

# 칸마다 ROS 환경을 불러온다. ROS_DOMAIN_ID는 이 셸의 값을 그대로 넘긴다.
env_cmd="source $ROS_SETUP; export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}; cd $(printf '%q' "$ROOT")"
# 칸 명령은 통째로 %q로 감싸 bash -c에 넘긴다. 따옴표가 섞인 인자도 깨지지 않는다.
bash_c() { printf 'bash -c %q' "$1"; }
cols=$(tput cols 2>/dev/null || echo 160)
rows=$(tput lines 2>/dev/null || echo 40)

launch=$(tmux new-session -d -P -F '#{pane_id}' -s "$SESSION" -n cell -x "$cols" -y "$rows" \
    "$(bash_c "$env_cmd; ros2 launch launch/giro_cell.launch.py$launch_args; echo; read -rp '엔터를 누르면 닫는다'; tmux kill-session -t =$SESSION")")
tmux select-pane -t "$launch" -T "런치 로그"

prev="$launch"
first_bottom=""
add_pane() {    # add_pane 제목 명령 : 아래 줄에 칸 하나를 더한다
    local dir=-v
    [ -n "$first_bottom" ] && dir=-h
    prev=$(tmux split-window "$dir" -P -F '#{pane_id}' -t "$prev" "$2")
    tmux select-pane -t "$prev" -T "$1"
    [ -z "$first_bottom" ] && first_bottom="$prev"
    return 0
}

arms=()
while IFS='|' read -r name ns arm; do
    [ -z "$name" ] && continue
    teleop_ns=""
    [ -n "$ns" ] && teleop_ns=" -r __ns:=/$ns"
    add_pane "벨트 $name" "$(bash_c "$env_cmd; python3 conveyor_teleop.py --ros-args -p speed:=$speed$teleop_ns; tmux send-keys -t $launch C-c; sleep 5; tmux kill-session -t =$SESSION")"
    [ -n "$arm" ] && arms+=("$arm")
done <<< "$plan"
for arm in "${arms[@]:-}"; do
    [ -z "$arm" ] && continue
    # 노드가 뜰 때까지 잠깐 기다린다. 못 찾아 끝나면 r과 엔터로 다시 해 본다. q는 그 칸만 닫는다.
    add_pane "팔 $arm" "$(bash_c "$env_cmd; sleep 3; while true; do python3 arm_teleop.py --ros --arm $arm --only; echo; read -rp '엔터를 누르면 닫는다(r 다음 엔터: 다시)' ans; [ \"\${ans:-}\" = r ] || break; done")"
done

# 위 칸이 크고 나머지는 한 줄로 아래에 고르게 놓는다.
tmux set -w -t "$launch" main-pane-height $(( rows > 24 ? rows - 12 : rows / 2 ))
tmux select-layout -t "$launch" main-horizontal
tmux set -t "$launch" mouse on
tmux set -t "$launch" pane-border-status top
tmux set -t "$launch" pane-border-format ' #{?pane_active,[입력 중] ,}#{pane_title} '
tmux select-pane -t "$first_bottom"
exec tmux attach -t "=$SESSION"
