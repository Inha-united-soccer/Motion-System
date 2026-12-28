#!/usr/bin/env python3
"""펌웨어의 device_gateway가 내보내는 버튼 신호의 이름을 바꾸거나 되돌린다. install.sh가 쓴다.

  patch_button_topic.py status  <device_gateway>      original, patched, unknown 중 하나를 출력
  patch_button_topic.py apply   <device_gateway>      이름을 바꾼다. 원본은 <파일>.bak로 남긴다
  patch_button_topic.py restore <device_gateway>      백업으로 되돌린다
  patch_button_topic.py config  <motion.cfg> <이름>   우리 설정의 button_topic을 바꾼다

실행 파일 안의 글자를 바꾸는 것이라 길이가 달라지면 파일이 망가진다. 그래서 마지막 글자만 바꾼다.
"""
import re
import shutil
import sys
from pathlib import Path

OLD = b"rt/button_event"  # 펌웨어가 듣는 원래 이름
NEW = b"rt/button_even2"  # 우리 프로그램만 듣는 이름


def status(path):
    data = Path(path).read_bytes()
    old, new = data.count(OLD), data.count(NEW)
    if old and not new:
        return "original"
    if new and not old:
        return "patched"
    return "unknown"


def _overwrite(path, data):
    # 같은 파일에 같은 길이로 덮어쓴다. 소유자와 권한이 그대로 남는다.
    # device_gateway가 돌고 있으면 리눅스가 쓰기를 막으므로, 멈추지 않은 채 바꾸는 실수도 막아 준다.
    with open(path, "r+b") as f:
        f.write(data)


def apply(path):
    path = Path(path)
    state = status(path)
    if state == "patched":
        return "already"  # 이미 바뀐 파일은 백업하지 않는다. 원본이 아닌 파일이 백업이 되면 안 된다
    if state != "original":
        raise SystemExit("버튼 신호 이름을 찾지 못했습니다. 아무것도 바꾸지 않았습니다.")
    data = path.read_bytes()
    backup = Path(f"{path}.bak")
    shutil.copy2(path, backup)
    if backup.read_bytes() != data:
        raise SystemExit("백업이 원본과 다릅니다. 아무것도 바꾸지 않았습니다.")
    _overwrite(path, data.replace(OLD, NEW))
    return "applied"


def restore(path):
    path = Path(path)
    if status(path) == "original":
        return "already"
    backup = Path(f"{path}.bak")
    # 펌웨어를 업데이트했다면 예전 백업은 지금 파일과 짝이 아니다. 그런 백업으로 덮어쓰면 안 된다.
    if not backup.exists() or backup.read_bytes().replace(OLD, NEW) != path.read_bytes():
        raise SystemExit("백업이 없거나 지금 파일과 짝이 맞지 않습니다. 되돌리지 않았습니다.")
    _overwrite(path, backup.read_bytes())
    return "restored"


def set_config_topic(cfg, name):
    if name.encode() not in (OLD, NEW):
        raise SystemExit(f"모르는 버튼 신호 이름입니다: {name}")
    text = Path(cfg).read_text()
    changed, count = re.subn(r"(?m)^(button_topic[ \t]+)\S+", lambda m: m.group(1) + name, text)
    if count != 1:
        raise SystemExit(f"{cfg}에 button_topic 줄이 하나 있어야 합니다.")
    Path(cfg).write_text(changed)
    return name


def main(argv):
    commands = {"status": status, "apply": apply, "restore": restore}
    try:
        if len(argv) == 3 and argv[1] in commands:
            print(commands[argv[1]](argv[2]))
        elif len(argv) == 4 and argv[1] == "config":
            print(set_config_topic(argv[2], argv[3]))
        else:
            raise SystemExit(__doc__)
    except PermissionError:
        raise SystemExit("권한이 없습니다. sudo로 실행하세요.")
    except OSError as error:
        raise SystemExit(f"파일을 읽거나 쓰지 못했습니다 ({error}). device_gateway가 아직 돌고 있을 수 있습니다.")


if __name__ == "__main__":
    main(sys.argv)
