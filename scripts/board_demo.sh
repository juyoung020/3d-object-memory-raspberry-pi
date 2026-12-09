#!/usr/bin/env bash
# 시연을 한 번에: VNC 화면 공유(board_vnc.sh) + 위치 · 물체 기억 · 뷰어 서버(board_run.sh, :8091).
# 실시간은 노트북 브라우저로 뷰어를 열고, lab(녹화 재생)은 보드 화면에 뷰어(board_view.sh)를 띄워 TigerVNC 로 본다.
#   bash scripts/board_demo.sh       실시간(D435)
#   bash scripts/board_demo.sh lab   연구실 3층 녹화(카메라만, ~/rec/trolley1126_go, 7.5 분)를 트롤리가 움직이기 1 초 전부터 실제 속도 · 15 Hz 로 재생
#   (trolley1126_go = trolley1126_move 의 rgb · depth 목록에서 서 있던 처음 30 초를 뺀 것, 사진은 같은 폴더를 가리킴)
#   Ctrl+C 로 모두 끝냄, 실행 기록은 data/memory/live.log
# 뒤에서 띄운 프로그램은 SIGINT 를 무시한 채 시작하므로(비대화 셸 규칙) 끝낼 때는 SIGTERM 을 보낸다
set -uo pipefail
cd "$(dirname "$0")/.."
export DISPLAY=${DISPLAY:-:0} XAUTHORITY=${XAUTHORITY:-$HOME/.Xauthority}
# 앞서 켠 데모(실시간 · lab)가 있으면 끄고 시작한다(같은 포트 8091 을 씀)
for p in $(pgrep -f "^bash scripts/board_demo.sh"); do [ "$p" != "$$" ] && kill -TERM "$p" 2>/dev/null; done
for i in $(seq 1 30); do pgrep -f "^target/release/ondevice" > /dev/null || break; sleep 0.5; done
bash scripts/board_vnc.sh || true
mkdir -p data/memory
SRC=(); [ "${1:-}" = lab ] && SRC=(--rec "$HOME/rec/trolley1126_go")
bash scripts/board_run.sh "${SRC[@]}" > data/memory/live.log 2>&1 &
RUN=$!
VIEW=
[ "${1:-}" = lab ] && { bash scripts/board_view.sh > /dev/null 2>&1 & VIEW=$!; }
stop() { trap - INT TERM EXIT; kill -TERM "$RUN" $VIEW 2>/dev/null; wait; exit 0; }
trap stop INT TERM EXIT
if [ -n "$VIEW" ]; then echo "실행 중: 보드 화면에 뷰어가 곧 뜸(20 초쯤) (기록 data/memory/live.log)"; else echo "실행 중: 노트북 · 폰 브라우저에서 http://$(hostname -I | cut -d' ' -f1):8091 (기록 data/memory/live.log)"; fi
wait "$RUN"
