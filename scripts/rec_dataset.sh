#!/bin/bash
# 실험용 녹화: 컬러 + 정렬 깊이(rsd_rec) + IMU 200 Hz(imu_rec)를 같은 시계로 ~/rec/ds_<시각> 에 바로 쓰고, 끝에 장면 빈틈을 센다.
# 사용: bash scripts/rec_dataset.sh [초=60] [장/초=15] [rsd_rec 인자…(예: --raw, --ae-cap 8)]
# 카메라를 쓰는 시연 프로그램(ondevice … --realsense)은 녹화 동안 끈다. 재생: ondevice slam --rsdrec ~/rec/ds_…/cam --imu-csv ~/rec/ds_…/imu0.csv
set -u
S=${1:-60}
FPS=${2:-15}
shift $(($# < 2 ? $# : 2))
REPO=$(cd "$(dirname "$0")/.." && pwd)
N=ds_$(date +%m%d_%H%M%S)
D=$HOME/rec/$N
mkdir -p "$D"
# 쓰기 반영을 작게 자주: 더러운 페이지 32 MB 부터 바로 쓰기 시작, 128 MB 에서 쓰는 쪽을 늦춤(몇 초씩 몰아 쓰다 멈추는 것을 막음, 재부팅까지 유지)
sudo -n /usr/sbin/sysctl -q vm.dirty_background_bytes=33554432 vm.dirty_bytes=134217728 ||
  echo "sysctl 실패: sudo sysctl vm.dirty_background_bytes=33554432 vm.dirty_bytes=134217728 를 직접 실행"
pkill -f "ondevice.*--realsense" && sleep 1
IP=
if [ -r /dev/i2c-1 ]; then
  sudo -n chrt -f 50 sudo -u "$USER" "$REPO/target/release/imu_rec" /dev/i2c-1 "$D/imu0.csv" $((S + 6)) > "$D/imu_log.txt" 2>&1 &
  IP=$!
  sleep 2
fi
echo "녹화 시작 ($S 초, $FPS 장/초) — 장비를 움직이세요"
# 받기 스레드는 실시간 우선순위(SCHED_FIFO 50, 쓰기 · 목록 스레드는 rsd_rec 이 보통으로 내림). sudo 가 안 되면 보통 우선순위로
RT="sudo -n chrt -f 50 sudo -u $USER"
sudo -n true 2>/dev/null || RT=
$RT "$REPO/target/release/rsd_rec" "$D/cam" $((S * FPS)) --fps "$FPS" --skip 30 "$@" > "$D/cam_log.txt" 2>&1
[ -n "$IP" ] && wait "$IP"
echo "저장: $D"
tail -1 "$D/cam_log.txt"
[ -n "$IP" ] && tail -1 "$D/imu_log.txt"
# 빈틈: 이웃 장면 시각 차가 2/장/초 를 넘는 곳
awk -v fps="$FPS" 'BEGIN { lim = 2 / fps } NR > 1 { d = $1 - p; if (d > lim) { n++; s += d } } { p = $1 } END { printf "장면 %d, 빈틈(> %.3f 초) %d 곳, 합 %.2f 초\n", NR, lim, n, s }' "$D/cam/rgb.txt"
echo "frames.tsv 줄(머리줄 뺌): $(($(wc -l < "$D/cam/frames.tsv") - 1))"
du -sh "$D"
