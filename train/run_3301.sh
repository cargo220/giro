#!/usr/bin/env bash
# 이 PC(현장 PC)의 사진과 원기둥 판정 코드를 3301로 맞추고, 3301 GPU에서 학습·평가한 뒤 모델과 보고서를 가져온다.
#
#   train/run_3301.sh                  # 맞추기 → 학습·평가 → models/cylinder_ad.pt와 runs/cylinder-<시각>/ 가져오기
#   train/run_3301.sh sync             # 맞추기만
#   train/run_3301.sh --parts M1 NG-M1 # 뒤의 인자는 train/cylinder_train.py로 넘긴다
#
# 3301은 테일스케일 100.72.102.121이고 ~/.ssh/config의 Host 3301(root)로 붙는다. `ssh 3301`처럼 숫자만 쓰는 이름은
# 별칭이 있을 때만 된다(별칭이 없으면 숫자를 IP로 읽는다). 3301의 파이썬은 /root/venvs/giro(torch, ultralytics).
# 사진(dataset/)은 --delete로 이 PC와 똑같이 맞춘다. 3301 쪽에만 있던 사진은 지워진다(2026-12-14 현장 세션 요청).
set -euo pipefail

HOST=${GIRO_3301:-3301}
PY=/root/venvs/giro/bin/python
ROOT=$(cd "$(dirname "$0")/.." && pwd)

rsync -a --delete --info=stats1 "$ROOT/dataset/" "$HOST:giro/dataset/"
rsync -a "$ROOT/cylinder_ad.py" "$ROOT/cylinder_judge.py" "$ROOT/ring_judge.py" "$ROOT/ring_unwrap.py" "$HOST:giro/"
rsync -a --exclude __pycache__ "$ROOT/train/" "$HOST:giro/train/"
rsync -a "$ROOT/config/cylinder.json" "$HOST:giro/config/"
echo "맞춤: dataset/, 판정 코드 → $HOST:~/giro"
ssh "$HOST" 'cd ~/giro/dataset/frames 2>/dev/null && for d in */; do printf "  %-10s %s장\n" "${d%/}" "$(ls "$d" | grep -c "\.png$")"; done' || true

if [ "${1:-}" = "sync" ]; then
    exit 0
fi

STAMP=$(date +%Y%m%d-%H%M%S)
ssh "$HOST" "cd ~/giro && $PY train/cylinder_train.py --out runs/cylinder-$STAMP --model models/cylinder_ad.pt $*"
mkdir -p "$ROOT/models" "$ROOT/runs"
rsync -a "$HOST:giro/runs/cylinder-$STAMP" "$ROOT/runs/"
rsync -a "$HOST:giro/models/cylinder_ad.pt" "$ROOT/models/cylinder_ad.pt"
echo "가져옴: models/cylinder_ad.pt, runs/cylinder-$STAMP/report.md"
