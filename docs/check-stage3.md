# 로봇 확인 가이드: 3단계 (WALK → 정책 실행)

3단계는 세 번에 나눠 확인한다. 지금은 **3A**만 있다. 3B(매달고 정책 실행)와 3C(바닥)는 정책을 연결한 뒤에 더한다.

## 3A. 조이스틱과 토픽이 들어오는지 (관절에 힘 없음)

확인 도구(`motion_check`)로 신호가 들어오는지만 본다. 관절 명령은 보내지 않는다.

- 로봇을 눕히거나 매단다. **STAND와 WALK는 누르지 않는다.**
- 이 단계의 코드는 WALK를 눌러도 정책을 켜지 않는다. 준비 자세까지만 된다.

### 1. 새 코드 받기 (로봇에서)

```bash
cd ~/Workspace/motion_system && git fetch && git switch stage3-walk && git pull && ./scripts/install.sh
```

- [ ] `100% tests passed, 0 tests failed out of 14`가 나온다.
- [ ] `ls build/motion_check`로 파일이 있는지 본다.
- 컴파일 오류가 나면 출력 전체를 보낸다. 조이스틱과 토픽을 받는 코드는 로봇에서 처음 빌드한다.

### 2. 조이스틱

**조이스틱을 끈 채로** 켠다.

```bash
./build/motion_check joystick
```

- [ ] 그 뒤 조이스틱을 켜고 스틱을 민다. 아래와 같은 줄이 나온다.

```
연결 1  왼쪽 스틱 앞 +0.52 왼 -0.10  오른쪽 스틱 앞 +0.00 왼 +0.00  LB 0 RB 0 LT 0 RT 0  앞 신호에서 0.03초
```

- [ ] 왼쪽 스틱을 **앞으로** 밀면 `앞`이 +, **왼쪽으로** 밀면 `왼`이 +이다. 오른쪽 스틱도 같다.
- [ ] LB를 누르면 `LB 1`이 된다.
- [ ] 스틱을 **가만히 밀고 있을 때** 줄이 계속 나오는지, 움직일 때만 나오는지 적는다. `(지난 1초 동안 신호 N개)`의 N도 적는다.
- [ ] 조이스틱을 끈다. `조이스틱이 빠졌습니다`가 나오는지 적는다.
- [ ] **스틱을 끝까지 민 채로 조이스틱을 끈다.** 마지막 줄의 값이 0으로 돌아오는지, `조이스틱이 빠졌습니다`가 나오는지, 아무것도 안 나오는지 적는다.

마지막 항목이 중요하다. 아무것도 안 나오면 조이스틱이 끊겼을 때 로봇이 계속 걷게 되므로, 막는 규칙을 더한 뒤에 다음으로 간다.

**값이 하나도 안 나오면** 신호 이름이 다른 것이다. 아래로 이름을 찾아 `config/topics.cfg`의 `joystick_topic`에 적고 다시 켠다.

```bash
sudo grep -a -o 'rt/remote_controller[a-z_0-9]*' /opt/booster/bin/container/device_gateway
```

### 3. 힘 없음에서 조이스틱을 만져도 그대로인지

```bash
./scripts/run.sh
```

- [ ] F1을 길게 눌러 힘 없음이 된 뒤, 스틱을 밀고 LB를 누른다. 관절이 움직이지 않고, 로그에 `로봇 모드`가 새로 나오지 않는다(CUSTOM 그대로).
- LT+BACK은 누르지 않는다. 펌웨어가 DAMP로 바꾼다.
- 끝나면 F1 → Ctrl+C.

### 4. 토픽

**`motion_check`와 우리 프로그램은 `source`가 필요 없다.** ROS를 쓰지 않고 Booster SDK로 토픽을 받으며, 공 형식(`vision_interface/msg/Ball`)을 읽는 코드가 우리 폴더 안에 들어 있다. INHA_Soccer를 빌드하거나 source하지 않아도 된다.

`source`가 필요한 것은 아래에서 `ros2` 명령을 치는 터미널뿐이다.

| 명령 | 그 터미널에서 필요한 것 |
|---|---|
| `ros2 topic pub ... geometry_msgs/msg/Vector3` | ROS만 (`source /opt/ros/<버전>/setup.bash`) |
| `ros2 topic echo /booster_vision/ball` | ROS와 INHA_Soccer의 `install/setup.bash`. 공 형식이 INHA_Soccer에 있기 때문이다 |

**토픽을 보내는 쪽은 `ROS_LOCALHOST_ONLY=1`로 켜야 한다** (로봇에서 확인함, 2026-12-28). 우리 프로그램은 `127.0.0.1`(로봇 안)로만 통신하고, ROS 2는 그대로 두면 랜 쪽으로만 자기를 알려서 서로를 찾지 못한다. INHA-Player를 켜는 터미널과 `ros2` 명령을 치는 터미널에서 먼저 아래를 친다.

```bash
export ROS_LOCALHOST_ONLY=1
```

- 서로 통신하는 프로그램(vision, brain 등)은 모두 같은 설정으로 켠다. 섞이면 서로를 못 찾는다.
- `ros2 topic echo`가 안 보이면 `ros2 daemon stop`을 한 번 친다.
- 이 설정에서도 INHA-Player가 로봇 상태를 받는지 본다: `ros2 topic hz /low_state`가 500 Hz쯤 나와야 한다.

위 설정으로 INHA-Player의 vision을 켠 뒤:

```bash
./build/motion_check topics
```

1초마다 아래처럼 나온다.

```
공   /booster_vision/ball      30 Hz  x 1.20 y -0.10 conf 0.85
목표 /motion_system/goal      (안 옴)
킥   /motion_system/kick      (안 옴)
머리 /motion_system/head      (안 옴)
```

- [ ] 공이 카메라에 보일 때 공 줄에 값이 나온다. x는 앞쪽 거리(m), y는 왼쪽이 +이다.
- [ ] 다른 터미널에서 아래를 켜면 목표 줄에 `10 Hz  x 1.00 y 0.00 theta 0.00`이 나온다.

```bash
ros2 topic pub -r 10 /motion_system/goal geometry_msgs/msg/Vector3 "{x: 1.0, y: 0.0, z: 0.0}"
```

**안 나올 때 알려 줄 것**

| 보이는 것 | 뜻 |
|---|---|
| 목표는 나오는데 공만 안 나온다 | 공 형식을 읽는 코드의 문제. `ros2 topic echo /booster_vision/ball --once`의 출력을 보낸다 |
| 둘 다 안 나온다 | 보내는 쪽이 `ROS_LOCALHOST_ONLY=1`이 아니다. 위의 `export`를 친 터미널에서 다시 켠다 |

### 5. 보낼 것

- 2번의 출력(특히 스틱을 민 채로 껐을 때), 4번의 출력
- 아래 명령의 출력. 정책 파일을 읽는 방법을 정하는 데 쓴다.

```bash
find / -name 'libonnxruntime.so*' 2>/dev/null; find / -name onnxruntime_cxx_api.h 2>/dev/null; lsb_release -ds
```
