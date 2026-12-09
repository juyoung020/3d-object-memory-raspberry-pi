#!/usr/bin/env bash
# 보드 화면(HDMI, DISPLAY :0)을 VNC 로 내보낸다: PC 의 TigerVNC Viewer 에서 <보드 주소>:1(포트 5901)로 접속.
#   bash scripts/board_vnc.sh   (처음 한 번 `tigervncpasswd` 로 접속 비밀번호를 ~/.config/tigervnc/passwd 에 정함)
# 서버는 TigerVNC 의 x0vncserver(sudo apt install tigervnc-scraping-server). 이미 돌고 있으면 그대로 둠.
# 화면 읽기에 CPU 를 70 %까지 쓰고 20 ms 마다 살펴 클릭 반응을 빠르게 한다(기본 35 % · 30 ms 는 데모 중 느림).
set -euo pipefail
export DISPLAY=${DISPLAY:-:0} XAUTHORITY=${XAUTHORITY:-$HOME/.Xauthority}
PW=$HOME/.config/tigervnc/passwd
pgrep -x X0tigervnc > /dev/null && { echo "VNC: 이미 켜짐(:5901)"; exit 0; }
[ -f "$PW" ] || { echo "VNC: 먼저 tigervncpasswd 로 비밀번호를 정하세요" >&2; exit 1; }
setsid -f x0vncserver -display "$DISPLAY" -rfbport 5901 -localhost no -rfbauth "$PW" -SecurityTypes VncAuth -MaxProcessorUsage 70 -PollingCycle 20 \
  > /tmp/board_vnc.log 2>&1 < /dev/null
echo "VNC: TigerVNC Viewer 에서 $(hostname -I | cut -d' ' -f1):1"
