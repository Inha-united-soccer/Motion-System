#!/usr/bin/env bash
# Mac에서 실행한다. 로봇의 ~/Workspace/motion_system으로 복사하고, 로봇에서 빌드와 시험을 돌린다.
# 로봇에 이미 있는 config/는 덮어쓰지 않는다. 덮어쓰려면 --config를 붙인다.
set -euo pipefail

host="" config=false
for arg in "$@"; do
  case "$arg" in
    --config) config=true ;;
    -*) host=""; break ;;
    *) host="$arg" ;;
  esac
done
if [ -z "$host" ] || [[ "$host" == *[:/]* ]]; then
  echo "사용법: $0 booster@<로봇 IP> [--config]"
  echo "로봇 주소만 적습니다. 넣을 폴더는 이 스크립트가 정합니다 (~/Workspace/motion_system)."
  exit 1
fi

cd "$(dirname "$0")/.."
dest="Workspace/motion_system"  # 로봇의 홈 폴더 기준
rsync -a --delete --exclude=/.git --exclude=/.superpowers --exclude=/build --exclude=/logs --exclude=/config \
  ./ "$host:$dest/"
if $config; then
  rsync -a config/ "$host:$dest/config/"
else
  rsync -a --ignore-existing config/ "$host:$dest/config/"
fi

ssh "$host" "cd $dest"' && cmake -S . -B build && cmake --build build -j2 && ctest --test-dir build --output-on-failure && ls build/motion_guard build/motion_runner build/motion_check'
