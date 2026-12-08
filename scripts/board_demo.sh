#!/usr/bin/env bash
# 시연을 한 번에: VNC 화면 공유(board_vnc.sh) + 위치 · 물체 기억 · 뷰어 서버(board_run.sh, :8091) + 보드 화면에 뷰어(board_view.sh).
#   bash scripts/board_demo.sh   (Ctrl+C 로 모두 끝냄, 실행 기록은 data/memory/live.log)
set -euo pipefail
cd "$(dirname "$0")/.."
export DISPLAY=${DISPLAY:-:0} XAUTHORITY=${XAUTHORITY:-$HOME/.Xauthority}
bash scripts/board_vnc.sh || true
mkdir -p data/memory
bash scripts/board_run.sh > data/memory/live.log 2>&1 &
RUN=$!
VIEW=
trap 'kill -INT $RUN 2>/dev/null; [ -n "$VIEW" ] && kill $VIEW 2>/dev/null; wait' INT TERM EXIT
bash scripts/board_view.sh > /dev/null 2>&1 &
VIEW=$!
echo "실행 중: 보드 화면에 뷰어, PC · 폰은 http://$(hostname -I | cut -d' ' -f1):8091 (기록 data/memory/live.log)"
wait $RUN
