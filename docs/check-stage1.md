# 로봇 확인 가이드: 0단계와 1단계

F1을 길게 누르면 CUSTOM(힘 없음)으로 바뀌고, LED와 음성이 나오는지 확인한다. 이 단계의 코드는 관절에 힘을 주지 않는다.

위에서부터 순서대로 하고, 한 단계가 통과해야 다음으로 간다. 안 되는 곳이 나오면 거기서 멈추고 [6. 보내 줄 것](#6-보내-줄-것)을 보낸다.

## 시작 전에

- **로봇을 매달거나 눕힌다.** DAMP가 되면 로봇은 힘이 빠져 쓰러진다.
- **STAND와 WALK 버튼은 누르지 않는다.** 이 단계에서는 펌웨어가 아직 버튼을 듣고 있어서, 누르면 펌웨어가 로봇을 움직인다.
- **INHA-Player와 `booster_deploy`를 끈다.** 관절 명령을 보내는 프로그램이 있으면 우리 프로그램은 CUSTOM에 들어가지 않는다.
- 로봇에 ssh 터미널을 두 개 연다. **A**는 프로그램 실행용, **B**는 확인용이다.

**멈추는 방법** (어느 것이든 로봇이 DAMP가 된다)

1. 로봇의 F1을 누른다.
2. 터미널 A에서 Ctrl+C를 누른다.
3. 리모컨의 LT+BACK을 누른다.

## 1. 로봇 상태 확인 (로봇에서, 읽기만 한다)

```bash
cat /opt/booster/version.txt
ls /usr/local/lib/libbooster_robotics_sdk.a /usr/local/include/booster/robot/b1/b1_loco_client.hpp
which cmake g++ rsync paplay pactl
ros2 topic info /joint_ctrl
cat /sys/devices/system/cpu/isolated; ulimit -r
```

| 볼 것 | 통과 기준 |
|---|---|
| 펌웨어 버전 | 적어 둔다 |
| SDK 파일 두 개 | 둘 다 있다. **없으면 멈춘다.** C++용 SDK를 먼저 설치해야 한다 |
| `cmake`, `g++`, `rsync`, `paplay`, `pactl` | 모두 경로가 나온다 |
| `/joint_ctrl`의 Publisher count | 0이다. 0이 아니면 관절 명령을 보내는 프로그램이 아직 켜져 있다 |
| 떼어 둔 코어, 실시간 권한 | 적어 둔다 |

2단계 준비용으로 아래 결과도 같이 적어 둔다. 이 단계에서는 쓰지 않는다.

```bash
sudo grep -c "rt/button_event" /opt/booster/bin/container/device_gateway
cat /opt/booster/Gait/configs/K1/task_instruction.yaml
```

## 2. 복사와 빌드 (Mac에서)

```bash
/Users/jaewook/Desktop/Robocup-RL/motion_system/scripts/deploy.sh booster@<로봇 IP>
```

- 비밀번호를 세 번까지 물을 수 있다.
- 로봇의 `~/Workspace/motion_system`에 복사하고, 로봇에서 빌드와 시험을 돌린다.

| 결과 | 뜻 |
|---|---|
| `100% tests passed, 0 tests failed out of 5`와 `build/motion_guard`, `build/motion_runner`, `build/motion_check`가 나옴 | 통과 |
| `Booster SDK가 없어 규칙과 시험만 빌드합니다`가 나옴 | C++용 SDK가 없다. 멈춘다 |
| 컴파일 오류 | 진짜 SDK로는 처음 빌드하는 것이라 나올 수 있다. 오류 전체를 보낸다 |

## 3. 하나씩 확인 (로봇의 `~/Workspace/motion_system`에서)

로봇은 DAMP 상태로 둔다. 여기서 쓰는 `motion_check`는 관절 명령과 모드 변경을 보내지 않는다.

### 3-1. 버튼

```bash
./build/motion_check buttons
```

- [ ] F1을 짧게 누르면 `버튼 0(F1)  이벤트 0(PRESS_DOWN)`과 `이벤트 1(PRESS_UP)`이 나온다.
- [ ] F1을 길게 누르면 `이벤트 5(LONG_PRESS_START)`가 나온다. 그 줄의 `앞 이벤트에서 N초`를 적는다. 이것이 "길게"의 시간이다.
- Ctrl+C로 끝낸다.

### 3-2. 관절

```bash
./build/motion_check joints
```

- [ ] `모드 DAMP`와 관절 22개가 0.5초마다 나온다.
- [ ] 팔을 손으로 움직이면 그 관절의 각도가 바뀐다.
- `수신 N Hz, 가장 긴 간격 M ms`를 적는다.
- Ctrl+C로 끝낸다.

### 3-3. LED

```bash
./build/motion_check led 255 180 0
```

```bash
./build/motion_check led 255 0 255
```

```bash
./build/motion_check led 0 255 0
```

- [ ] 차례로 노란색, 자홍색, 초록색이 3초 켜졌다가 펌웨어 색(파란색)으로 돌아온다.
- [ ] 출력의 응답이 두 번 모두 0이다.
- 색이 구분하기 어려우면 알려 준다. `config/motion.cfg`에서 바꿀 수 있다.

### 3-4. 소리

```bash
paplay sounds/custom_mode.wav
```

- [ ] "custom mode"가 들린다.
- 안 들리면 `pactl info`와 `pactl list sinks short`의 결과를 보낸다.

## 4. F1 길게 → 힘 없음

터미널 A에서 켠다.

```bash
./scripts/run.sh
```

켜지면 이렇게 나온다. 줄마다 앞에 시각이 붙고, 줄의 순서는 조금 달라도 된다.

```
소리 출력: (USB 스피커 이름)
로그: logs/(날짜-시각).log
감시 시작: 비상 (F1을 길게 누르면 시작)
로봇 모드: DAMP
상태: 비상
모션 프로그램 시작
관절 명령 N Hz, 가장 긴 간격 M ms      ← 5초마다
```

`주의: 우선순위를 높이지 못했습니다`는 이 단계에서는 괜찮다. 적어만 둔다.

터미널 B에서는 모드를 계속 본다.

```bash
./build/motion_check joints
```

### 확인 순서

| 번호 | 할 일 | 통과 기준 |
|---|---|---|
| 4-1 | F1을 길게 누른다 | "custom mode"가 들리고 LED가 노란색이 된다. 터미널 A에 `로봇 모드: CUSTOM`, `상태: 힘 없음`이 나온다. **바뀌는 순간 관절이 스스로 움직이지 않는다** |
| 4-2 | 팔과 다리를 손으로 움직인다 | 버티지 않고 부드럽게 따라온다 |
| 4-3 | F1을 짧게 누른다 | 바로 LED가 파란색이 되고 `로봇 모드: DAMP`, `상태: 비상`이 나온다 |
| 4-4 | F1을 길게 눌러 켠 뒤, F1을 누르고 5초 동안 떼지 않는다 | 누르는 순간 DAMP가 되고, 누르고 있는 동안 다시 켜지지 않는다. 떼고 다시 길게 누르면 켜진다 |
| 4-5 | 힘 없음에서 터미널 A에 Ctrl+C | `DAMP로 바꿨습니다`가 나오고 끝난다. LED는 파란색이다 |
| 4-6 | 다시 켜고 힘 없음에서 터미널 B에 `pkill -9 motion_runner` | DAMP가 되고, 터미널 A가 `모션 프로그램이 끝났습니다`와 함께 끝난다 |
| 4-7 | 다시 켜고 힘 없음에서 터미널 B에 `pkill -9 motion_guard` | DAMP가 된다. `pgrep -l motion_`에 `motion_guard`와 `motion_runner`가 없다 |
| 4-8 | 다시 켜고 힘 없음에서 터미널 A 창을 닫는다 | DAMP가 된다 (터미널 B와 LED로 확인) |
| 4-9 | 다시 켜고 힘 없음에서 Mac의 Wi-Fi를 끈다 | 로봇은 CUSTOM에 그대로 있다. F1을 누르면 DAMP가 된다 |
| 4-10 | 4-1과 4-3을 10번 되풀이한다 | 매번 같다 |

4-7을 한 뒤에는 한 번 정상으로 끝내 준다. `run.sh`를 켜고, F1을 길게 눌러 힘 없음으로 만든 뒤, Ctrl+C로 끝낸다. 강제로 끝내면 "CUSTOM에 힘 0으로 들어가기" 설정이 펌웨어에 남는데, 정상으로 끝낼 때 원래대로 돌아간다. 로봇을 재부팅해도 돌아간다.

## 5. 안 될 때

| 증상 | 뜻과 할 일 |
|---|---|
| **CUSTOM에 들어갈 때 관절이 스스로 움직인다** | F1을 누르고 **여기서 멈춘다.** 로그를 보낸다 |
| 노란색이 되었다가 F1을 떼면 바로 파란색으로 돌아간다 | 펌웨어도 F1에 반응하는 것이다. 고장이 아니다. 로그를 보낸다. 2단계의 버튼 이름 변경을 먼저 해야 한다 |
| `다른 프로그램이 관절을 움직이는 명령을 보내고 있어 CUSTOM에 들어가지 않습니다` | INHA-Player나 `booster_deploy`가 켜져 있다. 끄고 다시 한다 |
| `모션 프로그램이 아직 힘 없는 명령을 보내지 않아 CUSTOM에 들어가지 않습니다` | 관절 상태가 들어오지 않는다. 3-2를 다시 확인한다 |
| `CUSTOM 요청: 응답 N`에서 N이 0이 아니다 | 펌웨어가 모드 변경을 거절했다. 로그를 보낸다 |
| `CUSTOM 진입 방식 1 요청: 응답 N (지원하지 않는 펌웨어일 수 있음)` | 예전 펌웨어에서는 나올 수 있다. 4-1에서 관절이 움직이지 않았으면 통과이다. 적어만 둔다 |
| F1을 길게 눌러도 아무 줄도 안 나온다 | 버튼 신호가 오지 않는다. 3-1을 다시 확인한다 |
| 소리만 안 난다 | 3-4를 다시 확인한다 |
| LED만 안 바뀐다 | 로그에 `주의: LED 요청 실패`가 있는지 본다 |
| `이미 실행 중입니다` | 앞에서 켠 것이 남아 있다. `pgrep -l motion_`로 확인한다 |

## 6. 보내 줄 것

- 1번의 명령 결과 전체
- 3-1의 F1 길게 시간, 3-2의 수신 속도
- 4번 표에서 통과하지 못한 번호와 그때 본 것
- 로그 파일. Mac에서 가져온다.

```bash
scp "booster@<로봇 IP>:Workspace/motion_system/logs/*.log" ~/Desktop/
```
