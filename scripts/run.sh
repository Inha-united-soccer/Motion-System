#!/usr/bin/env bash
# 로봇에서 모션 시스템을 켠다. 끝내기: Ctrl+C
set -u
cd "$(dirname "$0")/.."

# 터미널이 없으면 ssh가 끊겨도 종료 신호가 오지 않아, 로봇이 CUSTOM에 남을 수 있다.
if ! [ -t 0 ]; then
  echo "로봇에 ssh로 접속한 뒤 그 터미널에서 실행하세요. (한 줄로 실행하려면 ssh -t)"
  exit 1
fi
trap '' TSTP TTIN TTOU  # Ctrl+Z로 멈추면 F1을 듣지 못하므로 무시한다

# 펌웨어가 버튼을 듣지 못하게 돼 있는지 확인한다. 펌웨어도 버튼을 들으면, F1으로 켜도 펌웨어가 곧바로 DAMP로 되돌린다.
gateway="${MOTION_GATEWAY_FILE:-/opt/booster/bin/container/device_gateway}"
tool="python3 -B scripts/patch_button_topic.py status"
topic=$(awk '$1 == "button_topic" {print $2}' config/motion.cfg)
state=$($tool "$gateway" 2>/dev/null || sudo -n $tool "$gateway" 2>/dev/null || echo unreadable)
case "$state $topic" in
  "patched rt/button_even2") ;;
  "unreadable "*)
    echo "시작하지 않습니다. 펌웨어 파일을 읽을 수 없어 버튼 신호 이름을 확인하지 못했습니다."
    echo "  파일: $gateway"
    exit 1
    ;;
  *)
    echo "시작하지 않습니다. 펌웨어가 버튼을 듣고 있거나, 버튼 신호 이름이 서로 다릅니다."
    echo "  펌웨어 파일: $state, 우리 설정: $topic"
    echo "  ./scripts/install.sh를 실행한 뒤 다시 켜세요. 상태는 ./scripts/install.sh --status로 봅니다."
    exit 1
    ;;
esac

# USB 스피커를 기본 출력으로 고른다. 10초 안에 못 찾아도 모션은 시작한다.
if command -v pactl >/dev/null; then
  for _ in $(seq 10); do
    sink=$(pactl list sinks short 2>/dev/null | awk 'tolower($2) ~ /usb/ {print $2; exit}')
    [ -n "$sink" ] && break
    sleep 1
  done
  if [ -n "$sink" ]; then
    pactl set-default-sink "$sink" && echo "소리 출력: $sink"
  else
    echo "주의: USB 스피커를 찾지 못했습니다. 소리 없이 시작합니다."
  fi
fi

mkdir -p logs
log="logs/$(date +%Y%m%d-%H%M%S).log"
echo "로그: $log"
# 기록하는 tee는 Ctrl+C나 ssh 끊김에 먼저 죽지 않게 해서, 끝나는 과정까지 로그에 남긴다.
exec ./build/motion_guard > >(trap '' INT HUP TERM; exec tee "$log") 2>&1
