# motion_system

**처음 쓰는 사람은 [사용 안내](docs/motion_system_guide.pdf)를 먼저 본다.** 설치, 버튼 사용법, 주의사항이 있다.

Booster K1의 몸체 버튼으로 우리 모션을 켜고 끄는 프로그램이다. 3단계까지 들어 있다: F1 길게 → 힘 없음, STAND 2초 → 준비 자세, WALK 2초 → 정책 실행(걷기·킥).

## 프로그램

| 프로그램 | 하는 일 |
|---|---|
| `motion_guard` | 감시. F1과 로봇 모드(DAMP/CUSTOM)를 맡고, `motion_runner`를 켠다. 로봇에서는 이것만 실행한다. |
| `motion_runner` | 모션. 관절 명령(힘 없음, 준비 자세, 정책), LED, 음성을 맡는다. |
| `motion_check` | 버튼, 관절, LED, 조이스틱, 토픽, 정책 파일을 하나씩 확인하는 도구. 관절 명령과 모드 변경은 보내지 않는다. |

## 폴더

| 폴더 | 역할 |
|---|---|
| `apps/` | 프로그램 시작 파일만 |
| `guard/` | 감시: F1 규칙, CUSTOM 진입 판단, 모션 프로그램 켜고 끄기 |
| `motion/` | 모션: 상태 규칙, 상태별 관절 명령(힘 없음, 준비 자세, 정책, 넘어짐, 일어나기), 명령 고르기, 상태 알림(LED·음성), 제어 루프 |
| `robot/` | 로봇 입출력(관절, 버튼, 조이스틱, 토픽)과 정책 파일 읽기. Booster SDK와 ONNX Runtime은 여기서만 쓴다 |
| `common/` | 설정 읽기, 로그, 코어 고정 |
| `config/`, `models/`, `sounds/`, `scripts/`, `tests/` | 설정 파일(`topics.cfg`는 토픽 이름), 정책 파일, 음성 파일, 실행 스크립트, 규칙 시험 |
| `third_party/onnxruntime/` | ONNX Runtime의 헤더. 라이브러리 파일은 로봇에 있는 것을 쓴다 |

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

정책 실행(3단계)은 아래 순서로 읽는다.

13. `common/types.h`의 `MotionCommand`: 정책에 주는 명령(로봇 기준 목표 `x y theta`, 킥)
14. `motion/command_source.h`, `.cpp`와 `tests/test_command_source.cpp`: 조이스틱 → 토픽 → `0 0 0` 가운데 명령을 고른다
15. `motion/policy.h`, `.cpp`와 `tests/test_policy.cpp`: **정책에 관한 모든 계산.** `step()`부터 읽는다. 공 → 킥 → 목표 오차 → 걸음 박자 → 입력 516개 → 모델 → 관절 목표 순서이다. 맨 위의 값들은 학습과 같아야 한다
16. `motion/fall.h`, `.cpp`: 넘어짐 판단(45°)과 머리 보호
17. `motion/motion_state`: WALK, STAND, 넘어짐 전환. `motion/commander`: 정책 실행(기본 자세로 옮긴 뒤 정책의 목표를 유지)과 넘어짐의 명령
18. `motion/runner.cpp`의 `controlLoop()`와 `policyStep()`: 관절 명령은 500 Hz, 정책은 20 ms마다 한 번
19. `robot/joystick`, `robot/topics`(공 형식은 `robot/ball_message`, 걷기·킥 명령 형식은 `robot/goal_message`), `robot/onnx_model`: 조이스틱, 토픽, 정책 파일

넘어진 뒤 일어나기는 아래 순서로 읽는다.

20. `motion/getup.h`, `.cpp`와 `tests/test_getup.cpp`: **일어나기 정책에 관한 모든 계산.** B-Human의 fast 일어나기 정책(`models/K1_fast_standup.onnx`, 출처는 `models/NOTICE.md`)을 쓴다. `step()`은 입력 72개 → 모델 → 목표(지금 관절각 + 출력)이고, `command()`는 최대 토크 안에서만 움직이도록 보낼 각도를 정한다. 맨 위의 값들은 정책 파일과 짝이다
21. `motion/motion_state`: **일어나기와 걷기를 엮는 규칙은 모두 여기에 있다.** 넘어짐 → 넘어져 누움 → 일어나기 → 정책 실행
22. `motion/command_source`의 `getUpSignal()`: "일어나도 된다" 신호(BT의 `angular.x`, 조이스틱 RB를 누른 순간). `robot/goal_message`가 `angular.x`를 읽는다
23. `motion/commander`(일어난 뒤에는 기본 자세로 옮기지 않고 바로 정책을 돌린다)와 `motion/runner.cpp`의 `getUpStep()`

## 넘어진 뒤 일어나기

```
정책 실행, 준비 자세 ─ 45° 넘게 기울어짐 → 넘어짐(힘을 빼고 2초) → 넘어져 누움 ─ 0.5초 멈춤 + 신호 → 일어나기 ─ 안정됨 → 정책 실행
```

- **신호가 있어야 일어난다.** BT가 보내는 goal의 `angular.x`가 1이거나, 조이스틱 RB를 한 번 누르면 된다. 신호는 넘어져 누운 상태에서만 듣는다. 서 있거나 걷는 중, 힘 없음에서는 아무 일도 하지 않는다. RB는 넘어져 누운 동안 한 번 누르면 기억한다.
- **누워서 0.5초 동안 멈춰 있어야 시작한다**(각속도 15°/s 미만). 손에 들려 움직이는 동안에는 시작하지 않는다.
- 시작한 뒤에는 신호가 꺼져도 끝까지 일어난다. 멈추려면 조이스틱 LT+BACK을 누른다(F1도 되지만 로봇 등에 있으니 일어나는 로봇에 손을 뻗지 않는다).
- 다 일어나면 준비 자세를 거치지 않고 바로 걷기 정책으로 넘어간다. "다 일어났다"는 것은 기울기가 8° 미만이고 다리 관절이 기준 자세에서 23° 안인 것이 0.4초 이어진 것이다. 몸이 멈췄는지(각속도)는 보지 않는다. 로봇에서는 일어선 뒤에도 몸이 계속 움직여서, 멈추기를 기다리면 끝나지 않았다.
- 3초 안에 못 일어나면 힘을 빼고 다시 눕는다. 세 번 실패하면 힘 없음이 된다. 그때는 사람이 일으켜 세우고 STAND → WALK로 다시 시작한다. 실패한 까닭은 로그의 `일어나기 실패 ... 끝날 때` 줄에 남는다. 그 아래에는 일어나는 동안의 기울기, 다리, 각속도가 0.2초마다 남는다(성공했을 때도 남는다).
- 힘 없음에서 누워 있는 로봇은 STAND를 눌러도 움직이지 않는다. 세운 뒤에 누른다.
- 넘어져 누운 로봇을 사람이 세워 1초가 지나면 힘 없음이 된다.
- 조정하는 값(시도 횟수, 시간 제한, 다 일어났다는 기준)은 `config/motion.cfg`의 "일어나기" 묶음에 있다. 정책에 묶인 값(기준 자세, kp, kd, 최대 토크)은 `motion/getup.cpp`에 있다.
- **BT의 신호가 켜져 있으면 로봇은 넘어지고 2초 뒤 스스로 일어난다.** 2초는 45°를 넘은 순간부터 센다. 그래서 신호가 켜져 있을 때는 로봇을 손으로 눕히지 않는다.
- BT 없이 신호를 시험할 때는 `scripts/send_goal.py`를 쓴다. 로봇이 비상이거나 힘 없음일 때 한 번 켜 두고 키로 값을 바꾼다(로봇이 서 있을 때 ros2 프로그램을 켜고 끄면 관절 상태가 잠깐 끊겨 주저앉을 수 있다).

## 토픽 (BT가 보내는 것)

이름은 `config/topics.cfg`에서 바꾼다. 좌표는 모두 로봇 기준이다(x 앞, y 왼쪽, 각도는 왼쪽으로 도는 쪽이 +). **보내는 쪽은 `ROS_LOCALHOST_ONLY=1`로 켜야 한다.** 우리 프로그램은 로봇 안(`127.0.0.1`)으로만 통신한다.

| 토픽 | 형식 | 뜻 |
|---|---|---|
| `/booster_vision/ball` | `vision_interface/msg/Ball` | 공 위치 `x y`(m)와 `confidence`. 0.4 이상만 쓴다 |
| `/motion_system/goal` | `geometry_msgs/msg/Twist` | 걷기와 킥. `linear.x`, `linear.y` = 목표까지 남은 거리(m), `angular.z` = theta(rad), `linear.z` = 킥 신호(0.5 이상이면 킥), `angular.x` = 일어나기 허락(0.5 이상이면 넘어졌을 때 스스로 일어난다. 매번 지금 값을 넣는다). 걷기일 때 theta는 남은 회전각, 킥일 때는 찰 방향(0이면 앞)이고 x, y는 쓰지 않는다. 킥 신호가 켜져 있는 동안 공을 차러 간다. 계속 보낸다. 0.5초 안 오면 제자리에 선다 |
| `/motion_system/head` | `geometry_msgs/msg/Vector3` | `y` = 머리 pitch, `z` = 머리 yaw (rad). 2초 안 오면 공을 본다 |

조이스틱에 입력이 있으면(스틱을 밀었거나 LB를 눌렀으면) 조이스틱이 토픽보다 먼저이다. 조이스틱 RB는 넘어져 누운 상태에서 한 번 누르면 일어나게 하는 신호이다. LT+BACK은 어느 상태에서나 비상(힘 빼기)이다.

## 빌드와 실행

로봇에서 코드를 받는다. 처음 한 번만 한다.

```bash
cd ~/Workspace && git clone https://github.com/Inha-united-soccer/Motion-System.git
```

새 코드를 받을 때마다 아래를 실행한다. 빌드와 시험을 하고(로봇에 있는 ONNX Runtime 라이브러리를 찾아 쓴다. `third_party/onnxruntime/README.md` 참고), 펌웨어가 몸체 버튼을 듣지 못하게 버튼 신호의 이름을 바꾼다. 이름이 이미 바뀌어 있으면 빌드만 한다. 이름을 되돌릴 때는 `./scripts/install.sh -d`를 쓴다.

```bash
cd ~/Workspace/Motion-System && git pull && ./scripts/install.sh
```

켠다.

```bash
./scripts/run.sh
```

- **한 번 켜면 터미널을 닫거나 ssh가 끊겨도 계속 돈다.** 랜선을 뽑고 시험해도 된다. 부팅할 때 자동으로 켜지지는 않는다(아직 없음).
- 끄기: 그 화면에서 Ctrl+C, 또는 다른 터미널에서 `./scripts/run.sh --stop`. 로봇은 DAMP가 된다.
- 다시 접속해서 로그만 보기: `./scripts/run.sh --log` (Ctrl+C를 눌러도 프로그램은 계속 돈다)
- 프로그램이 도는 동안 로봇을 멈추는 방법은 로봇의 F1과 조이스틱 LT+BACK이다. ssh가 없어도 된다.

Mac에는 Booster SDK가 없어서 규칙과 시험만 빌드된다.

```bash
cmake -S . -B build && cmake --build build && ctest --test-dir build --output-on-failure
```

## 로봇에서 확인

로봇에서 확인하는 순서는 [docs/check-stage1.md](docs/check-stage1.md)(F1, 버튼 이름 바꾸기), [docs/check-stage2.md](docs/check-stage2.md)(STAND, 준비 자세), [docs/check-stage3.md](docs/check-stage3.md)(WALK, 정책 실행), [docs/check-stage-getup.md](docs/check-stage-getup.md)(넘어진 뒤 일어나기)에 있다.
