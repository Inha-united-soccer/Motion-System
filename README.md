# motion_system

Booster K1의 몸체 버튼으로 우리 모션을 켜고 끄는 프로그램이다. 지금은 2단계(F1 길게 → 힘 없음, STAND 2초 → 준비 자세)까지 들어 있다.

## 프로그램

| 프로그램 | 하는 일 |
|---|---|
| `motion_guard` | 감시. F1과 로봇 모드(DAMP/CUSTOM)를 맡고, `motion_runner`를 켠다. 로봇에서는 이것만 실행한다. |
| `motion_runner` | 모션. 관절 명령, LED, 음성을 맡는다. |
| `motion_check` | 버튼, 관절, LED를 하나씩 확인하는 도구. 관절 명령과 모드 변경은 보내지 않는다. |

## 폴더

| 폴더 | 역할 |
|---|---|
| `apps/` | 프로그램 시작 파일만 |
| `guard/` | 감시: F1 규칙, CUSTOM 진입 판단, 모션 프로그램 켜고 끄기 |
| `motion/` | 모션: 상태 규칙, 상태별 관절 명령(힘 없음, 준비 자세), 상태 알림(LED·음성), 제어 루프 |
| `robot/` | 로봇 입출력. Booster SDK는 여기서만 쓴다 |
| `common/` | 설정 읽기, 로그, 코어 고정 |
| `config/`, `sounds/`, `scripts/`, `tests/` | 설정 파일, 음성 파일, 실행·복사 스크립트, 규칙 시험 |

## 코드 읽는 순서

규칙 파일은 `tests/`의 같은 이름 시험을 같이 보면 된다. 시험이 사용 예시이다.

1. `common/types.h`: 용어. 로봇 모드, 버튼, 관절 명령
2. `apps/guard_main.cpp`: 켜지는 순서. 중복 실행 방지 → 모션 프로그램 만들기 → 통신 열기 → 감시 시작
3. `guard/guard_logic.h`, `.cpp`와 `tests/test_guard_logic.cpp`: F1 규칙
4. `guard/command_watch.h`, `.cpp`: CUSTOM에 들어가도 안전한지 판단
5. `guard/guard.h`, `.cpp`: `run()`부터 읽는다. 버튼 처리 → 모드 요청 → 모드 확인, 끝낼 때는 `shutdown()`
6. `guard/runner_process.h`, `.cpp`: 모션 프로그램을 켜고 끄는 방법
7. `apps/runner_main.cpp`: 모션 프로그램의 시작
8. `motion/motion_state.h`, `.cpp`와 `tests/test_motion_state.cpp`: 비상, 힘 없음, 준비 자세 전환 규칙. 버튼을 2초 누른 것은 `motion/hold_detector`가 판단한다
9. `motion/runner.h`, `.cpp`: `controlLoop()`가 핵심이다. 관절 상태 → 상태 판단 → 관절 명령
10. `motion/commander`: 상태별로 어떤 명령을 보낼지 정한다. 여기서 `motion/limp`(힘 없음), `motion/prepare`(준비 자세로 천천히 이동), `motion/pose_file`(자세 파일 읽기)을 쓴다. `motion/indicator`는 LED와 음성이다
11. `robot/`: 로봇과 실제로 주고받는 부분. `joint_io` → `mode` → `buttons` → `led`, `sound`, `joints` 순서로 필요할 때 본다
12. 나머지: `common/config`, `common/cpu`, `common/log`, `scripts/install.sh`, `scripts/run.sh`, `apps/check_main.cpp`

## 빌드와 실행

로봇에서 코드를 받는다. 처음 한 번만 한다.

```bash
cd ~/Workspace && git clone https://github.com/Inha-united-soccer/Motion-System.git motion_system
```

새 코드를 받을 때마다 아래를 실행한다. 빌드와 시험을 하고, 펌웨어가 몸체 버튼을 듣지 못하게 버튼 신호의 이름을 바꾼다. 이름이 이미 바뀌어 있으면 빌드만 한다. 이름을 되돌릴 때는 `./scripts/install.sh -d`를 쓴다.

```bash
cd ~/Workspace/motion_system && git pull && ./scripts/install.sh
```

켠다. 끝내기는 Ctrl+C이다.

```bash
./scripts/run.sh
```

Mac에는 Booster SDK가 없어서 규칙과 시험만 빌드된다.

```bash
cmake -S . -B build && cmake --build build && ctest --test-dir build --output-on-failure
```

## 로봇에서 확인

로봇에서 확인하는 순서는 [docs/check-stage1.md](docs/check-stage1.md)(F1, 버튼 이름 바꾸기)와 [docs/check-stage2.md](docs/check-stage2.md)(STAND, 준비 자세)에 있다.
