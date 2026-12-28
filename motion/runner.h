#pragma once
#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "common/config.h"
#include "motion/commander.h"
#include "motion/indicator.h"
#include "motion/motion_state.h"
#include "robot/buttons.h"
#include "robot/joint_io.h"
#include "robot/mode.h"

// 모션 프로그램의 본체. 스레드와 로봇 입출력을 맡는다.
// 관절 상태를 받을 때마다 상태를 정하고(MotionStateMachine) 그 상태의 관절 명령(Commander)을 한 번 보낸다.
class Runner {
 public:
  // connectRobot() 뒤에 만든다. 로봇 상태를 받는 스레드는 이때 쓰던 코어(5번)에서 돈다.
  explicit Runner(const Config& config);

  // stop이 true가 될 때까지 돈다. 끝나기 전에 로봇이 CUSTOM이면 DAMP로 바꾼다.
  void run(const std::atomic<bool>& stop);

 private:
  struct Measured {
    unsigned long count = 0;  // 지금까지 받은 개수. 0이면 아직 못 받음
    JointState joints;
  };
  struct ButtonInput {
    Button button;
    ButtonEvent event;
    double time;
  };

  void onJointState(const JointState* state);  // 수신 스레드
  void onButton(int button, int event);        // 수신 스레드
  void controlLoop();                          // 제어 스레드 (4번 코어)
  void updateMode();
  void loadPrepare();                          // 제어 스레드
  void report(double seconds);

  MotionStateMachine machine_;  // 제어 스레드만 쓴다
  Commander commander_;         // 제어 스레드만 쓴다
  std::unique_ptr<StateIndicator> indicator_;

  std::mutex mutex_;  // measured_와 inputs_를 지킨다
  std::condition_variable wake_;
  Measured measured_;
  std::vector<ButtonInput> inputs_;

  std::atomic<RobotMode> mode_{RobotMode::kUnknown};
  std::atomic<double> mode_time_{0.0};  // 모드를 마지막으로 읽은 시각
  std::atomic<bool> stopping_{false}, finished_{false};
  std::atomic<int> writes_{0}, bad_states_{0};
  std::atomic<double> longest_gap_{0.0};

  // 아래는 만들어지는 순간부터 다른 스레드가 위의 값을 쓰기 시작하므로 마지막에 둔다.
  ModeClient mode_client_;
  JointCommandSender commands_;
  JointStateListener joint_states_;
  ButtonListener buttons_;
  std::thread control_;
};
