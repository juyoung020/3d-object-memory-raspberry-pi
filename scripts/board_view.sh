#!/bin/bash
# 보드(Pi 5) 화면(HDMI, DISPLAY :0)에 뷰어를 띄운다: 같은 보드에서 도는 ondevice --serve 의 서버를 Chromium 앱 창(키오스크)으로.
#   [Q="metrics=1"(2 초마다 fps · 위치→화면 지연을 서버 로그로)] bash scripts/board_view.sh [포트=8091] [코어=0-1] [디버깅 포트=9222]
# 보드에서 실행(ssh 로 부르면 DISPLAY=:0 로 화면에 뜸). GPU: V3D 로 WebGL(ANGLE → GLES), 화면 맞춤 그리기 그대로(화질 그대로).
# CPU: 브라우저 전체를 코어 0 · 1 에 묶고 nice 10 — 위치 · NPU 를 굶기지 않게(보드 실시간 IMU 모드에서 코어 0 하나일 때보다 그리기 11–12 → 5–6 ms, 물체 기억 27–28 kf/s 그대로).
# 디버깅 포트로 PC 에서 프레임 시간을 잰다: ssh -L 9222:localhost:9222 <보드>
set -euo pipefail
PORT=${1:-8091}; CORE=${2:-0-1}; DBG=${3:-9222}
export DISPLAY=${DISPLAY:-:0} XAUTHORITY=${XAUTHORITY:-$HOME/.Xauthority}
# 한글 입력: 데스크톱과 같은 fcitx5(한글 · Ctrl+Space 또는 한/영 키로 전환). ssh 로 띄워도 입력기에 붙게
export GTK_IM_MODULE=${GTK_IM_MODULE:-fcitx} QT_IM_MODULE=${QT_IM_MODULE:-fcitx} XMODIFIERS=${XMODIFIERS:-@im=fcitx}
# 시연 동안 화면을 켜 둠: X 화면 보호기 · DPMS(기본 10 분 뒤 꺼짐)를 끔. 꺼진 화면에서는 Chromium 이 1 초에 한 번만 그린다
xset s off -dpms 2>/dev/null || true; xset dpms force on 2>/dev/null || true
B=$(command -v chromium || command -v chromium-browser)
# 서버가 /api/mode 에 답할 때까지 기다린 뒤 띄움(5 분 넘으면 그만둠). 프로필의 페이지 캐시는 매번 지움: 옛 판 뷰어 화면이 잠깐이라도 나오지 않게
for i in $(seq 1 600); do curl -s -o /dev/null "http://localhost:$PORT/api/mode" && break; sleep 0.5; done
curl -s -o /dev/null "http://localhost:$PORT/api/mode" || { echo "뷰어 서버(:$PORT)가 답하지 않음" >&2; exit 1; }
rm -rf "$HOME/.cache/ondevice-view/Default/Cache" "$HOME/.cache/ondevice-view/Default/Code Cache" "$HOME/.cache/ondevice-view/Default/Service Worker"
exec taskset -c "$CORE" nice -n 10 "$B" --app="http://localhost:$PORT/${Q:+?$Q}" --kiosk --noerrdialogs --disable-infobars --password-store=basic \
  --no-first-run --disable-features=Translate --password-store=basic --user-data-dir="$HOME/.cache/ondevice-view" \
  --use-angle=gles --enable-gpu-rasterization --ignore-gpu-blocklist --disable-background-timer-throttling \
  --remote-debugging-port="$DBG"
