#!/usr/bin/env bash
# 로봇에서 실행한다. 펌웨어가 몸체 버튼(F1, STAND, WALK)을 듣지 못하게 버튼 신호의 이름을 바꾼다.
#   ./scripts/install.sh            이름을 바꾼다. 원본은 device_gateway.bak로 남긴다
#   ./scripts/install.sh -d         원래대로 되돌린다
#   ./scripts/install.sh --status   지금 상태를 보여 준다. 아무것도 바꾸지 않는다
# 바꾸거나 되돌릴 때 booster-daemon을 잠깐 멈추므로 로봇의 힘이 빠진다. 매달거나 눕혀 놓고 한다.
set -euo pipefail
cd "$(dirname "$0")/.."

gateway="${MOTION_GATEWAY_FILE:-/opt/booster/bin/container/device_gateway}"  # 시험할 때만 다른 파일을 쓴다
tool=(python3 -B scripts/patch_button_topic.py)
version_file="${MOTION_VERSION_FILE:-/opt/booster/version.txt}"  # 시험할 때만 다른 파일을 쓴다

show_status() {
  # 버전 파일에는 구분선이 섞여 있다. 구분선과 빈 줄을 빼고 앞의 세 줄을 보여 준다.
  echo "펌웨어 버전:     $(grep -v '^[-=[:space:]]*$' "$version_file" 2>/dev/null | head -3 | tr '\n' ' ' || echo '알 수 없음')"
  echo "booster-daemon:  $(systemctl is-active booster-daemon 2>/dev/null || true)"
  echo "펌웨어 파일:     $(sudo "${tool[@]}" status "$gateway")   (original: 원래 이름, patched: 바꾼 이름)"
  echo "백업 파일:       $(sudo test -f "$gateway.bak" && echo 있음 || echo 없음)"
  echo "우리 설정:       $(awk '$1 == "button_topic" {print $2}' config/motion.cfg)"
}

case "${1:-}" in
  --status) show_status; exit 0 ;;
  "") action=apply; want=patched; topic=rt/button_even2 ;;
  -d) action=restore; want=original; topic=rt/button_event ;;
  *) sed -n '2,6p' "$0"; exit 1 ;;
esac

if pgrep -x motion_guard >/dev/null || pgrep -x motion_runner >/dev/null; then
  echo "우리 프로그램이 켜져 있습니다. 먼저 끄세요 (run.sh를 켠 터미널에서 Ctrl+C)."
  exit 1
fi

state=$(sudo "${tool[@]}" status "$gateway")
if [ "$state" = "$want" ]; then
  "${tool[@]}" config config/motion.cfg "$topic" >/dev/null
  echo "펌웨어 파일은 이미 원하는 상태입니다. booster-daemon은 멈추지 않았습니다."
  show_status
  exit 0
fi
if [ "$state" = unknown ]; then
  echo "펌웨어 파일에서 버튼 신호 이름을 찾지 못했습니다. 아무것도 바꾸지 않았습니다."
  exit 1
fi
if [ "$action" = restore ] && ! sudo test -f "$gateway.bak"; then
  echo "백업 파일이 없습니다. 아무것도 바꾸지 않았습니다."
  exit 1
fi

echo "booster-daemon을 잠깐 멈춥니다. 멈추면 로봇의 힘이 빠집니다."
read -r -p "로봇을 매달았거나 눕혔습니까? 맞으면 yes를 입력하세요: " answer
if [ "$answer" != yes ]; then
  echo "취소했습니다. 아무것도 바꾸지 않았습니다."
  exit 1
fi

# 중간에 실패해도 booster-daemon은 반드시 다시 켠다.
trap 'echo "booster-daemon을 다시 켭니다."; sudo systemctl start booster-daemon' EXIT
sudo systemctl stop booster-daemon
for _ in $(seq 20); do  # device_gateway가 끝날 때까지 최대 10초 기다린다
  pgrep -x device_gateway >/dev/null || break
  sleep 0.5
done
sudo "${tool[@]}" "$action" "$gateway" >/dev/null
"${tool[@]}" config config/motion.cfg "$topic" >/dev/null
trap - EXIT
echo "booster-daemon을 다시 켭니다."
sudo systemctl start booster-daemon

echo
show_status
echo
echo "로봇이 다시 준비될 때까지 30초쯤 기다린 뒤, ./build/motion_check buttons로 버튼 신호가 오는지 확인하세요."
