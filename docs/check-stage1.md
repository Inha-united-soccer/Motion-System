# 로봇 확인 가이드: 0단계와 1단계

F1을 길게 누르면 CUSTOM(힘 없음)으로 바뀌고, LED와 음성이 나오는지 확인한다. 이 단계의 코드는 관절에 힘을 주지 않는다.

위에서부터 순서대로 하고, 한 단계가 통과해야 다음으로 간다. 안 되는 곳이 나오면 거기서 멈추고 [7. 보내 줄 것](#7-보내-줄-것)을 보낸다.

**지금까지 (2026-12-28):** 1~3번은 통과했다. F1으로 CUSTOM에 들어간 뒤 0.5초 안에 펌웨어가 DAMP로 되돌리는 것을 확인했다. 그래서 4번(버튼 이름 바꾸기)을 먼저 한다.

## 시작 전에

- **로봇을 매달거나 눕힌다.** DAMP가 되면 로봇은 힘이 빠져 쓰러진다.
- **4번을 하기 전에는 STAND와 WALK 버튼을 누르지 않는다.** 펌웨어가 버튼을 듣고 있어서, 누르면 펌웨어가 로봇을 움직인다.
- **INHA-Player와 `booster_deploy`를 끈다.** 관절 명령을 보내는 프로그램이 있으면 우리 프로그램은 CUSTOM에 들어가지 않는다.
- 로봇에 ssh 터미널을 두 개 연다. **A**는 프로그램 실행용, **B**는 확인용이다.

**멈추는 방법** (어느 것이든 로봇이 DAMP가 된다)

1. 로봇의 F1을 누른다. 우리 프로그램이 켜져 있을 때만 된다(4번 이후).
2. 터미널 A에서 Ctrl+C를 누른다. 터미널 A가 없으면 다른 터미널에서 `./scripts/run.sh --stop`.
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

## 2. 코드 받기와 빌드 (로봇에서)

처음에는 코드를 받는다.

```bash
cd ~/Workspace && git clone https://github.com/Inha-united-soccer/Motion-System.git
```

그 뒤로는 새 코드만 받는다.

```bash
cd ~/Workspace/Motion-System && git pull
```

받은 뒤에는 `install.sh`를 실행한다. 빌드와 시험을 하고, 4번의 버튼 이름 바꾸기까지 한다. 이름이 이미 바뀌어 있으면 빌드만 하고 끝난다.

```bash
./scripts/install.sh
```

| 결과 | 뜻 |
|---|---|
| `100% tests passed`가 나오고 `build/`에 `motion_guard`, `motion_runner`, `motion_check`가 생김 | 통과 |
| `프로그램이 만들어지지 않았습니다` | C++용 Booster SDK가 없다. 멈춘다 |
| 컴파일 오류 | 오류 전체를 보낸다 |

버튼 이름을 아직 바꾸고 싶지 않으면 `로봇을 매달았거나 눕혔습니까?` 질문에 `yes`가 아닌 것을 입력한다. 빌드는 이미 끝난 상태로 남는다.

## 3. 하나씩 확인 (로봇의 `~/Workspace/Motion-System`에서)

로봇은 DAMP 상태로 둔다. 여기서 쓰는 `motion_check`는 관절 명령과 모드 변경을 보내지 않는다.

### 3-1. 버튼

```bash
./build/motion_check buttons
```

- [ ] F1을 짧게 누르면 `버튼 0(F1)  이벤트 0(PRESS_DOWN)`과 `이벤트 1(PRESS_UP)`이 나온다.
- [ ] F1을 길게 누르면 `이벤트 5(LONG_PRESS_START)`가 나온다. 그 줄의 `앞 이벤트에서 N초`가 "길게"의 시간이다.
- Ctrl+C로 끝낸다.

### 3-2. 관절

```bash
./build/motion_check joints
```

- [ ] `모드 DAMP`와 관절 22개가 0.5초마다 나온다.
- [ ] 팔을 손으로 움직이면 그 관절의 각도가 바뀐다.
- Ctrl+C로 끝낸다.

### 3-3. LED

```bash
./build/motion_check led 255 180 0
```

- [ ] 노란색이 3초 켜졌다가 펌웨어 색(파란색)으로 돌아온다. 출력의 응답이 두 번 모두 0이다.
- [ ] 숫자를 `255 0 255`(자홍색), `0 255 0`(초록색)으로 바꿔도 된다.
- 색이 구분하기 어려우면 알려 준다. `config/motion.cfg`에서 바꿀 수 있다.

### 3-4. 소리

```bash
paplay sounds/custom_mode.wav
```

- [ ] "custom mode"가 들린다.
- 안 들리면 `pactl info`와 `pactl list sinks short`의 결과를 보낸다.

## 4. 버튼 이름 바꾸기

펌웨어가 몸체 버튼을 듣지 못하게 한다. 이것을 하지 않으면 F1으로 CUSTOM에 들어가도 펌웨어가 곧바로 DAMP로 되돌린다.

**하는 일:** 펌웨어 파일 `/opt/booster/bin/container/device_gateway` 안의 버튼 신호 이름을 `rt/button_event`에서 `rt/button_even2`로 바꾼다. 원본은 같은 폴더에 `device_gateway.bak`로 남긴다.

**바꾼 뒤 달라지는 것**

- 펌웨어는 F1, STAND, WALK에 반응하지 않는다. 우리 프로그램이 꺼져 있으면 세 버튼은 아무 일도 하지 않는다.
- 리모컨은 그대로이다. DAMP는 LT+BACK, PREP은 LT+START이다.
- INHA-Player의 버튼 기능은 동작하지 않는다.
- 펌웨어를 업데이트하면 원래대로 돌아간다. 그때는 다시 실행한다.

### 4-1. 상태 보기 (아무것도 바꾸지 않는다)

```bash
./scripts/install.sh --status
```

- [ ] `booster-daemon: active`, `펌웨어 파일: original`, `백업 파일: 없음`, `우리 설정: rt/button_event`가 나온다.
- 다르게 나오면 바꾸지 말고 출력을 보낸다.

### 4-2. 바꾸기

**로봇을 매달거나 눕힌 뒤에 한다.** 도중에 `booster-daemon`이 잠깐 멈추면서 로봇의 힘이 빠진다.

```bash
./scripts/install.sh
```

- sudo 비밀번호를 묻는다. 그다음 질문에 `yes`를 입력한다.
- [ ] 끝에 `펌웨어 파일: patched`, `백업 파일: 있음`, `우리 설정: rt/button_even2`가 나온다.

### 4-3. 바꾼 뒤 확인 (30초쯤 기다린 뒤)

- [ ] `./build/motion_check joints`: 모드와 관절이 다시 나온다. 로봇이 다시 준비된 것이다.
- [ ] `./build/motion_check buttons`: 첫 줄에 `rt/button_even2`가 나오고, F1을 누르면 신호가 나온다.
- [ ] 매단 상태에서 STAND를 누른다. **로봇이 움직이지 않고**, 화면에 `버튼 1(STAND)`가 나온다.
- [ ] WALK를 누른다. 로봇이 움직이지 않고, 화면에 `버튼 2(WALK)`가 나온다.

2분이 지나도 관절이 나오지 않으면 되돌리고(아래), `systemctl status booster-daemon`의 출력을 보낸다.

### 되돌리기

```bash
./scripts/install.sh -d
```

- 바꾼 이름을 원래 이름으로 되돌린다. 백업 파일이 없어도 된다. 이것도 `booster-daemon`을 잠깐 멈추므로 매달거나 눕힌 뒤에 한다.
- 되돌린 뒤에는 재부팅하고, STAND를 눌러 펌웨어 준비 자세가 되는지 확인한다.

## 5. F1 길게 → 힘 없음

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

- `주의: 우선순위를 높이지 못했습니다`는 이 단계에서는 괜찮다. 적어만 둔다.
- `시작하지 않습니다`가 나오면 4번을 하지 않은 것이다.

터미널 B에서는 모드를 계속 본다.

```bash
./build/motion_check joints
```

### 확인 순서

| 번호 | 할 일 | 통과 기준 |
|---|---|---|
| 5-1 | F1을 1.5초 넘게 누른다 | "custom mode"가 들리고 LED가 힘 없음 색(`motion.cfg`의 `led_limp`)이 된다. 터미널 A에 `로봇 모드: CUSTOM`, `상태: 힘 없음`이 나온다. **바뀌는 순간 관절이 스스로 움직이지 않는다** |
| 5-2 | 손을 떼고 5초 기다린다 | LED 색과 CUSTOM이 그대로이다 |
| 5-3 | 팔과 다리를 손으로 움직인다 | 버티지 않고 부드럽게 따라온다 |
| 5-4 | STAND와 WALK를 눌러 본다 | 아무 일도 없다 |
| 5-5 | F1을 짧게 누른다 | 바로 LED가 파란색이 되고 `로봇 모드: DAMP`, `상태: 비상`이 나온다 |
| 5-6 | F1을 길게 눌러 켠 뒤, F1을 누르고 5초 동안 떼지 않는다 | 누르는 순간 DAMP가 되고, 누르고 있는 동안 다시 켜지지 않는다. 떼고 다시 길게 누르면 켜진다 |
| 5-7 | 힘 없음에서 리모컨 LT+BACK | DAMP가 된다. 그 뒤 F1을 길게 누르면 다시 켜진다 |
| 5-8 | 힘 없음에서 터미널 A에 Ctrl+C | `DAMP로 바꿨습니다`가 나오고 끝난다. LED는 파란색이다 |
| 5-9 | 다시 켜고 힘 없음에서 터미널 B에 `pkill -9 motion_runner` | DAMP가 되고, 터미널 A가 `프로그램이 끝났습니다`와 함께 끝난다 |
| 5-10 | 다시 켜고 힘 없음에서 터미널 B에 `pkill -9 motion_guard` | DAMP가 된다. `pgrep -l motion_`에 `motion_guard`와 `motion_runner`가 없다 |
| 5-11 | 다시 켜고 힘 없음에서 터미널 A 창을 닫는다 | **프로그램이 계속 돈다** (2026-12-28부터). CUSTOM과 LED 색이 그대로이고, F1을 누르면 DAMP가 된다. 터미널 B에서 `./scripts/run.sh --stop`으로 끈다 |
| 5-12 | 다시 켜고 힘 없음에서 Mac의 Wi-Fi를 끈다 | 로봇은 CUSTOM에 그대로 있다. F1을 누르면 DAMP가 된다 |
| 5-13 | 5-1과 5-5를 10번 되풀이한다 | 매번 같다 |

5-10을 한 뒤에는 한 번 정상으로 끝내 준다. `run.sh`를 켜고, F1을 길게 눌러 힘 없음으로 만든 뒤, Ctrl+C로 끝낸다. 강제로 끝내면 "CUSTOM에 힘 0으로 들어가기" 설정이 펌웨어에 남는데, 정상으로 끝낼 때 원래대로 돌아간다. 로봇을 재부팅해도 돌아간다.

## 6. 안 될 때

| 증상 | 뜻과 할 일 |
|---|---|
| **CUSTOM에 들어갈 때 관절이 스스로 움직인다** | F1을 누르고 **여기서 멈춘다.** 로그를 보낸다 |
| 4번을 했는데도 힘 없음 색이 되었다가 곧 파란색으로 돌아간다 | 터미널 A에 `DAMP 요청`이 없는데 `로봇 모드: DAMP`가 나오면 펌웨어가 바꾼 것이다. 로그와 `./scripts/install.sh --status`의 출력을 보낸다 |
| `시작하지 않습니다. 펌웨어가 버튼을 듣고 있거나, 버튼 신호 이름이 서로 다릅니다` | 4번을 하지 않았거나, 펌웨어 업데이트로 원래대로 돌아갔다. `./scripts/install.sh`를 실행한다 |
| `다른 프로그램이 관절을 움직이는 명령을 보내고 있어 CUSTOM에 들어가지 않습니다` | INHA-Player나 `booster_deploy`가 켜져 있다. 끄고 다시 한다 |
| `모션 프로그램이 아직 힘 없는 명령을 보내지 않아 CUSTOM에 들어가지 않습니다` | 관절 상태가 들어오지 않는다. 3-2를 다시 확인한다 |
| `CUSTOM 요청: 응답 N`에서 N이 0이 아니다 | 펌웨어가 모드 변경을 거절했다. 로그를 보낸다 |
| F1을 길게 눌러도 아무 줄도 안 나온다 | 버튼 신호가 오지 않는다. `./build/motion_check buttons`로 확인한다 |
| "custom mode"가 저절로 다시 나오거나 LED가 깜빡인다 | 관절 상태가 20 ms 넘게 끊긴 것이다. 로그를 보낸다 |
| 소리만 안 난다 | 3-4를 다시 확인한다 |
| LED만 안 바뀐다 | 로그에 `주의: LED 요청 실패`가 있는지 본다 |
| `이미 실행 중입니다` | 앞에서 켠 것이 남아 있다. `pgrep -l motion_`로 확인한다 |

## 7. 보내 줄 것

- 1번의 명령 결과 (특히 펌웨어 버전)
- 4번의 `install.sh` 출력
- 5번 표에서 통과하지 못한 번호와 그때 본 것
- 로그 파일. Mac에서 가져온다.

```bash
scp "booster@<로봇 IP>:Workspace/Motion-System/logs/*.log" .
```
