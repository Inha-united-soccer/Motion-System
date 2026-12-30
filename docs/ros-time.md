# Studio 가상 K1 실행

기본 CMake 설정은 실물용이다. 실물의 motion_guard, 버튼, 비상 정지, 시간 제한, 단조 시계는 기존 경로를 유지한다. 시뮬레이션은 ROS 2 Humble이 설치된 격리된 Linux 컨테이너 안에서 별도로 빌드한다. 실물 실행 파일에는 ROS 의존성을 추가하지 않는다.

## Studio에서 사용

1. 선수 패키지의 모션 라이브러리에서 Motion-System 저장소의 `main` 브랜치를 선택한다.
2. 사용하는 Linux CPU 아키텍처에 맞는 ONNX Runtime을 연결해 모션을 한 번 빌드한다. Studio가 원본 ONNX와 설정 파일을 실행 파일과 함께 보관한다.
3. `motion_runner`를 지원하는 브레인에 모션을 연결하고 가상 K1 한 대의 연결을 확인한다.

## 실행 규격

실행 파일과 모델·설정 경로는 저장소 루트의 `studio-motion-build.json`에 적는다. `INHA_STUDIO_VIRTUAL_MOTION=1`인 격리 Linux 빌더에서 `-DINHA_ROS_SIM=ON`, `-DONNXRUNTIME_LIBRARY=<Linux 공유 라이브러리>`로 빌드한다. 설치된 ROS 패키지의 share를 작업 디렉터리로 쓴다. 가상 실행에는 ROS 2 `use_sim_time=true`, Studio 가상 센서 연결, `INHA_STUDIO_OPERATOR_BUTTON=1`이 필요하다. 버튼을 보내지 못하는 이전 실행기는 호환 오류로 종료한다.

실물과 가상은 목표 수치 검사, 관절·모드 입력 제한, 상태 기계, 걷기·킥과 일어나기 모델, StepTimer를 공유한다. ROS 시계가 멈추면 제어 시간도 멈춘다. 추론은 새 표본에서만 수행한다. 잘못된 관절 입력은 버리고 마지막 정상 입력 시각을 유지한다. 20ms 동안 새 관절 입력이 없으면 기존 표본으로 제어를 확인하고, 100ms가 지나거나 모드가 2초 동안 확인되지 않으면 비상 상태에서 힘 없는 명령을 보낸다.

### 기동과 버튼

Studio 장치가 PREPARE에 들어가면 가상 입력 어댑터가 힘 없는 명령을 낸다. 실물 감시기와 같은 CommandWatch가 관절 명령을 구독해서 최근 100ms에 힘 없는 명령을 보았고 500ms 이내에 힘 있는 명령이 없을 때에만 CUSTOM을 요청한다. 가상 장치의 첫 PREPARE와 이 한 번의 모드 요청은 실물에서 작업자가 DAMP를 확인한 뒤 F1을 길게 누르는 절차를 대신한다. 실물의 펌웨어 진입 방식과 SDK 전환 재시도는 가상 장치에서 시험할 수 없다. 종료 때 CUSTOM이면 힘 없는 명령과 DAMP 전환을 요청한다. 장치가 먼저 종료되면 전환을 확인할 수 없다.

외부 가상 조작자가 `/studio/operator_button`에 `std_msgs/msg/UInt8`으로 버튼을 보낸다. STAND는 1/0, WALK는 3/2, F1 비상은 4/5가 각각 누름/해제다. 누른 동안 20Hz로 같은 신호를 반복한다. 0.2초 이상 끊기면 뗀 것으로 처리한다. 처음과 정비 후 모두 `limp`에서 STAND를 누르고 `prepare`에서 STAND를 뗀 뒤 WALK를 누른다. `policy`에서 WALK를 뗀다. 자세 조건과 누름 시간은 실물 상태 기계가 검사한다. `/studio/motion_ready`는 정책이 실행될 때 참이다.

### 일어나기와 상태 관찰

기본 설정은 `studio_auto_getup=false`다. 선수의 최근 목표에서 `angular.x >= 0.5`일 때 일어나기를 허락한다. 시작 전 환경 변수 `INHA_STUDIO_AUTO_GETUP=1`을 지정하거나 ROS 읽기 전용 시작 매개변수 `studio_auto_getup:=true`를 주면 넘어진 뒤 필요한 허락 하나를 대신한다. 유효한 목표가 없어도 이 허락이 적용된다. 자세·정지·시도 한도·완료 판정은 공통 상태 기계와 모델에서 계산한다. 이 도움을 켠 실행은 선수의 허락 신호 검증에서 제외한다.

`/studio/recovery_state`는 상태가 바뀌거나 시뮬레이션 시각으로 0.2초마다 보내는 관측용 JSON 문자열이다. `state`, `phase`(CUSTOM 승인 전 `pre_custom`, 승인 뒤 상태 이름), `auto_getup`, `attempts`, `failed`, `completed`, `ready`, `stamp_ns`를 기록한다. 심판·정비 상태를 받아 선수의 명령을 지우거나 기립 횟수를 늘리는 경로는 없다. 심판 정지 중 잘못된 목표가 오면 선수 코드가 보낸 그대로 명령 선택을 거친다.

`steps`는 실행한 걷기 정책 횟수다. `missed`는 연속 실행 사이 통째로 빠진 20ms 간격을 세는 추정치이며 정책이 중단된 시간은 제외한다. `duplicate_clock`은 ROS 수신 시각이 같은 정상 관절 표본 수, `max_gap_ns`는 해당 로그 구간에서 정상 표본 사이의 가장 긴 간격이다.
