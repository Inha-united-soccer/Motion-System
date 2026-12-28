#!/usr/bin/env bash
# 로봇에서 모션 시스템을 켠다. 한 번 켜면 터미널을 닫거나 ssh가 끊겨도 계속 돈다.
#   ./scripts/run.sh          켜고 로그를 보여 준다. 이미 켜져 있으면 로그만 이어서 보여 준다.
#                             이 화면에서 Ctrl+C를 누르면 프로그램을 끈다 (로봇은 DAMP가 된다).
#   ./scripts/run.sh --log    로그만 본다. Ctrl+C를 눌러도 프로그램은 계속 돈다.
#   ./scripts/run.sh --stop   프로그램을 끈다 (로봇은 DAMP가 된다).
# 프로그램이 도는 동안 로봇을 멈추는 방법: 로봇의 F1, 조이스틱 LT+BACK, 이 스크립트의 Ctrl+C나 --stop.
set -u
cd "$(dirname "$0")/.."
trap '' TSTP TTIN TTOU  # Ctrl+Z로 이 화면이 멈추지 않게 한다

guard_running() { pgrep -x motion_guard >/dev/null; }
any_running() { guard_running || pgrep -x motion_runner >/dev/null; }
latest_log() { ls -t logs/*.log 2>/dev/null | head -1; }

# 프로그램을 끈다. 감시 프로그램이 로봇을 DAMP로 바꾸고 모션 프로그램을 끝낸 뒤 스스로 끝난다.
stop_program() {
  if ! any_running; then
    echo "켜져 있지 않습니다."
    return 0
  fi
  echo "프로그램을 끕니다. 로봇은 DAMP가 됩니다."
  pkill -INT -x motion_guard
  for _ in $(seq 50); do  # 최대 10초
    any_running || break
    sleep 0.2
  done
  if any_running; then
    echo "10초 안에 끝나지 않았습니다. 로봇의 F1을 누르고, pgrep -a motion_ 으로 남은 프로그램을 확인하세요."
    return 1
  fi
  echo "껐습니다."
}

# 로그를 화면에 이어서 보여 준다. 프로그램이 끝나면 같이 끝난다.
#   $1: Ctrl+C를 눌렀을 때 할 일. stop이면 프로그램을 끄고, keep이면 보기만 끝낸다.
#   $2: 처음에 보여 줄 줄 수. +1이면 처음부터 모두.
follow() {
  local log tail_pid interrupted=0
  log=$(latest_log)
  if [ -z "$log" ]; then
    echo "로그 파일이 없습니다."
    return 1
  fi
  tail -n "$2" -f "$log" &
  tail_pid=$!
  trap 'interrupted=1' INT
  # 터미널이 닫히거나 ssh가 끊겼다: 보던 것만 끝낸다. 프로그램은 계속 돈다.
  trap 'kill $tail_pid 2>/dev/null; exit 0' HUP TERM
  while guard_running && [ $interrupted = 0 ]; do sleep 0.3; done
  kill $tail_pid 2>/dev/null
  wait $tail_pid 2>/dev/null
  trap - INT
  if [ $interrupted = 0 ]; then
    echo "프로그램이 끝났습니다."
    return 0
  fi
  echo
  if [ "$1" = stop ]; then
    stop_program
  else
    echo "로그 보기를 끝냅니다. 프로그램은 계속 돕니다."
  fi
}

case "${1:-}" in
  "") ;;
  --stop) stop_program; exit ;;
  --log) follow keep 30; exit ;;
  *) sed -n '2,7p' "$0"; exit 1 ;;
esac

if any_running; then
  echo "이미 켜져 있습니다. 로그를 이어서 보여 줍니다."
  echo "이 화면에서 Ctrl+C를 누르면 프로그램을 끕니다. 보기만 하려면 ./scripts/run.sh --log를 쓰세요."
  follow stop 30
  exit
fi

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
echo "터미널을 닫거나 ssh가 끊겨도 프로그램은 계속 돕니다. 끄려면 이 화면에서 Ctrl+C, 또는 ./scripts/run.sh --stop"

# 터미널과 떼어서 켠다(새 세션). 터미널이 닫힐 때 보내는 종료 신호를 받지 않고, 출력은 파일에만 쓴다.
python3 -c 'import os, sys
if os.fork(): os._exit(0)
os.setsid()
os.execv(sys.argv[1], sys.argv[1:])' ./build/motion_guard >>"$log" 2>&1 </dev/null
for _ in $(seq 20); do  # 켜질 때까지 최대 2초
  guard_running && break
  sleep 0.1
done
if ! guard_running; then
  echo "프로그램이 켜지지 않았습니다. 로그:"
  cat "$log"
  exit 1
fi
follow stop +1
