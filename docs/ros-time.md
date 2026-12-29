# Studio 가상 K1 실행

기본 CMake 설정은 실물용이다. 실물의 motion_guard, 버튼, 비상 정지, 시간 제한, 단조 시계는 기존 경로를 유지한다. 시뮬레이션은 ROS 2 Humble이 설치된 격리된 Linux 컨테이너 안에서 별도로 빌드한다. 실물 실행 파일에는 ROS 의존성을 추가하지 않는다.

## Studio에서 사용

1. 선수 패키지의 모션 라이브러리에서 Motion-System 저장소의 `main` 브랜치를 선택한다.
2. 사용하는 Linux CPU 아키텍처에 맞는 ONNX Runtime을 연결해 모션을 한 번 빌드한다. Studio가 원본 ONNX와 설정 파일을 실행 파일과 함께 보관한다.
3. `motion_runner`를 지원하는 브레인에 모션을 연결하고 가상 K1 한 대의 연결을 확인한다.

## 실행 규격

- Studio 빌더는 `INHA_STUDIO_VIRTUAL_MOTION=1` 환경에서 `-DINHA_ROS_SIM=ON`과 `-DONNXRUNTIME_LIBRARY=<Linux 공유 라이브러리>`를 지정한다. 기본값은 OFF다.
- 가상 실행 파일은 `inha_studio_motion/lib/inha_studio_motion/motion_runner`다. ROS 2의 `use_sim_time=true`와 Studio의 가상 센서 연결이 필요하다. 시계의 최초 유효 표본을 기다리고, 일시정지 중에는 같은 시각으로 정책을 반복하지 않는다. 역행하면 해당 실행을 중단한다.
- 실물과 가상이 `motion/runner.cpp`의 제어 단계와 원본 정책·자세 계산을 공유한다. 실물 하드웨어 통신은 기존 Booster SDK를 사용한다. 가상 노드는 `ros/`에서 센서와 목표를 받아 시뮬레이션 시간으로 20ms마다 추론하며 새 상태에 맞춰 SERIAL 22축 명령을 보낸다.
- 가상 K1은 PREPARE에서 제어권을 넘겨받아 Custom 응답과 상태를 확인한다. 처음 한 번만 가상 STAND·WALK 입력을 제공한다. `/studio/motion_ready`와 관절 명령을 확인한 후 Studio가 지지대를 해제한다. 낙상 후 준비 버튼을 자동으로 다시 누르지 않는다.
- 가상 `motion_runner` 프로세스는 ROS 초기화 전에 `RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS`를 설정한다. Fast DDS가 첫 관절 명령을 전송하는 동안 센서 처리가 밀리는 것을 줄이기 위한 설정이다. `/joint_ctrl`은 Reliable과 깊이 1을 유지한다. 첫 힘 없음 명령 뒤 서로 다른 ROS 시각의 연속 관절 표본을 확인하는 데 최대 500ms를 허용하며, 제어를 시작한 뒤에는 100ms 동안 표본이 없으면 중단한다. 두 제한은 시뮬레이션 시각으로 센다.
- `steps`와 `missed`는 실행한 정책 횟수와 놓친 시각의 개수다. 처리량이 부족할 때 같은 관측으로 밀린 정책을 몰아서 실행하지 않는다.
- 모션은 거리계를 따로 발행하지 않는다. 가상 장치와 선수 소스의 거리 보정은 Studio와 해당 선수 구성에서 관리한다.

모션 설정, 네트워크 입출력 규격, 실제 로봇용 안전 감시는 실물 검증 절차를 별도로 거친다.

## 가상 K1의 임시 자동 일어나기

Studio 1.1.1에서 이 기능을 사용하려면 Motion-System의 `main`을 다시 빌드하고 선수에 연결한 뒤 시작 로그의 `studio_auto_getup=true`를 확인한다. 설정은 가상 모션 실행 파일이 시작할 때 읽는다.

선수 브레인이 아직 일어나기 허락을 보내지 않아 가상 모션은 넘어져 누운 상태에서만 그 허락을 대신한다. 목표 토픽이 끊겨도 넘어짐 확인, 머리 보호, 누운 각도와 정지 시간, 시도 횟수와 센서 감시 조건을 모두 통과해야 한다. 실물 실행 파일은 기존 신호를 사용한다.

브레인에서 일어나기를 제어하려면 가상 실행 파일의 시작 명령에 `--ros-args -p studio_auto_getup:=false`를 추가한다. 이때는 유효한 목표 메시지의 `angular.x >= 0.5`가 필요하다.

일어나기 시도 제한과 일어선 자세 유지 시간은 ROS 시각으로 잰다. `getup_steps`와 `getup_missed`는 일어나기 모델이 20 ms마다 실행한 횟수와 놓친 횟수다. 표본이 늦어도 한 표본에서 한 번만 추론한다.

임시 허락과 ROS 시간 보정을 함께 되돌리려면 Studio에서 변경 전 커밋 `a3d828f`로 모션을 다시 빌드하고 선수에 연결한다.
