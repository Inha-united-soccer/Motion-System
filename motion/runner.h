#pragma once
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

#include "common/config.h"
#include "motion/command_source.h"
#include "motion/commander.h"
#include "motion/getup.h"
#ifndef INHA_ROS_SIM
#include "motion/indicator.h"
#endif
#include "motion/motion_state.h"
#include "motion/policy.h"
#include "motion/step_timer.h"
#include "robot/buttons.h"
#include "robot/joint_io.h"
#include "robot/joystick.h"
#include "robot/mode.h"
#include "robot/onnx_model.h"
#include "robot/topics.h"

// 모션 프로그램의 본체. 스레드와 로봇 입출력을 맡는다.
// 관절 상태를 받을 때마다(500 Hz) 상태를 정하고(MotionStateMachine) 그 상태의 관절 명령(Commander)을 한 번 보낸다.
// 정책 실행 상태에서는 20 ms마다(50 Hz) 정책(Policy)을 한 번 돌려 새 목표를 만든다.
// 일어나기 상태에서는 같은 간격으로 일어나기 정책(GetUp)을 돌린다.
class Runner {
 public:
#ifdef INHA_ROS_SIM
  explicit Runner(const Config& config);
  friend class Simulation;
  friend struct StudioGetUpTest;
#else
  // connectRobot() 뒤에 만든다. 로봇 상태를 받는 스레드는 이때 쓰던 코어(5번)에서 돈다.
  Runner(const Config& config, const TopicNames& topics);

  // stop이 true가 될 때까지 돈다. 끝나기 전에 로봇이 CUSTOM이면 DAMP로 바꾼다.
  void run(const std::atomic<bool>& stop);
#endif

 private:
  static constexpr auto kTick = std::chrono::milliseconds(20);
  static constexpr double kJointStateLost = 0.1;
  static constexpr double kModeTimeout = 2.0;
  struct Measured {
    unsigned long count = 0;  // 지금까지 받은 개수. 0이면 아직 못 받음
    JointState joints;
  };
  struct ButtonInput {
    Button button;
    ButtonEvent event;
    double time;
  };
  // 조이스틱과 토픽으로 마지막에 받은 값. 시각이 -1이면 받은 적이 없다.
  struct Received {
    Joystick joystick;
    TopicInput topics;  // 목표, 킥
    float ball_x = 0, ball_y = 0;
    double ball_time = -1;
    float head_pitch = 0, head_yaw = 0;
    double head_time = -1;
  };

  static Sensors sensorStatus(bool fresh, unsigned long count, double last_state, double last_mode,
                              RobotMode mode, double now) {
    Sensors sensors;
    sensors.low_state_ok = count != 0 && now - last_state < kJointStateLost;
    sensors.fresh = fresh;
    sensors.mode = now - last_mode < kModeTimeout ? mode : RobotMode::kUnknown;
    return sensors;
  }

  void initializePolicy();
  std::optional<JointCommand> controlStep(const Measured& m, const Received& received, Sensors sensors, double t);
#ifndef INHA_ROS_SIM
  void onJointState(const JointState* state);  // 수신 스레드
  void onButton(int button, int event);        // 수신 스레드
  void controlLoop();                          // 제어 스레드 (4번 코어)
#endif
  void policyStep(const Measured& m, const Received& received, double t);  // 제어 스레드
  void getUpStep(const Measured& m);                                       // 제어 스레드
#ifndef INHA_ROS_SIM
  void updateMode();
#endif
  void loadPrepare();                          // 제어 스레드
#ifndef INHA_ROS_SIM
  void report(double seconds);
  void reportChanges();                        // 제어 스레드가 남긴 일을 로그에 쓴다
  void reportGetUpTrace();                     // 방금 끝난 일어나기의 0.2초마다의 기록을 로그에 쓴다

#endif
  const Config config_;
  MotionStateMachine machine_;    // 제어 스레드만 쓴다
  Commander commander_;           // 제어 스레드만 쓴다
  CommandSource command_source_;  // 제어 스레드만 쓴다
  std::unique_ptr<OnnxModel> model_;  // 정책 파일. 읽지 못했으면 비어 있고 WALK가 동작하지 않는다
  Policy policy_;                 // 제어 스레드만 쓴다
  bool policy_failed_ = false;    // 제어 스레드만 쓴다. 정책 계산이 실패해서 다음 번에 힘을 뺀다
  double last_policy_ = 0;        // 제어 스레드만 쓴다. 직전에 정책을 돌린 시각
  std::unique_ptr<OnnxModel> getup_model_;  // 일어나기 정책 파일. 읽지 못했으면 비어 있고 넘어진 뒤 일어나지 않는다
  GetUp getup_;                   // 제어 스레드만 쓴다
  bool getup_started_ = false;
  double getup_since_ = 0;
  MotionState shown_ = MotionState::kEmergency;
  bool policy_started_ = false;
#ifdef INHA_ROS_SIM
  MotionCommand last_goal_;
  unsigned long kick_ticks_ = 0, steps_ = 0, getup_steps_ = 0;
#endif
  StepTimer policy_timer_{kPolicyDt};
  StepTimer getup_timer_{kGetUpDt};
  std::atomic<bool> stopping_{false};
#ifndef INHA_ROS_SIM
  std::unique_ptr<StateIndicator> indicator_;

  std::mutex mutex_;  // measured_, inputs_, received_를 지킨다
  std::condition_variable wake_;
  Measured measured_;
  std::vector<ButtonInput> inputs_;
  Received received_;

  std::atomic<RobotMode> mode_{RobotMode::kUnknown};
  std::atomic<double> mode_time_{0.0};  // 모드를 마지막으로 읽은 시각
  std::atomic<bool> finished_{false};
#endif
  std::atomic<int> writes_{0}, bad_states_{0};
  std::atomic<double> longest_gap_{0.0};

  // 제어 스레드는 로그를 직접 쓰지 않는다(출력이 막히면 제어가 늦어진다). 아래에 적어 두면 run()이 로그에 쓴다.
  std::atomic<int> policy_intervals_{0};                       // 5초 동안 정책을 돌린 간격의 수
  std::atomic<double> policy_span_{0.0}, policy_gap_{0.0};     // 그 간격의 합과 가장 긴 것 (초)
  std::atomic<double> policy_cost_{0.0};                       // 정책 계산에 걸린 가장 긴 시간 (초)
  std::atomic<int> command_from_{0};                           // 명령을 주는 쪽: 0 없음, 1 조이스틱, 2 토픽
  std::atomic<bool> kicking_{false};
  std::atomic<int> policy_failures_{0}, falls_{0};
  std::atomic<float> fall_roll_{0.f}, fall_pitch_{0.f};
  std::atomic<int> getup_starts_{0}, getup_ends_{0}, getup_fails_{0};  // 일어나기를 시작한, 끝낸, 실패한 횟수
  std::atomic<int> getup_try_{0};                                      // 이번에 넘어진 뒤 몇 번째 시도인지
  std::atomic<double> getup_seconds_{0.0};                             // 방금 끝나거나 실패한 시도에 걸린 시간
  std::atomic<float> getup_tilt_{0.f}, getup_gyro_{0.f}, getup_leg_{0.f};  // 그 시도의 마지막에 본 기울기, 각속도, 다리 관절 오차 (rad)
  // 그 시도의 0.2초마다의 기록(motion/getup의 GetUpTraceRow). 한 줄에 7개: 기울기, 다리, 각속도 최소, 최대, 최대일 때의 세 축.
  // 제어 스레드가 시도가 끝날 때 한 번 적고, 그 뒤에 끝낸/실패한 횟수를 올린다.
  std::array<std::atomic<float>, kGetUpTraceMax * 7> getup_trace_{};
  std::atomic<int> getup_trace_count_{0};

  // 아래는 만들어지는 순간부터 다른 스레드가 위의 값을 쓰기 시작하므로 마지막에 둔다.
#ifndef INHA_ROS_SIM
  ModeClient mode_client_;
  JointCommandSender commands_;
  JointStateListener joint_states_;
  ButtonListener buttons_;
  std::unique_ptr<JoystickListener> joystick_;  // 이 둘의 수신은 0~3번 코어에서 돈다
  std::unique_ptr<TopicListener> topics_;
  std::thread control_;
#endif
};
