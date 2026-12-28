#pragma once
#include "common/types.h"
#include "motion/hold_detector.h"

enum class MotionState { kEmergency, kLimp, kPrepare, kPolicy };  // 비상, 힘 없음, 준비 자세, 정책 실행

// 상태를 정할 때 보는 것.
struct Sensors {
  RobotMode mode = RobotMode::kUnknown;
  bool low_state_ok = false;    // 관절 상태가 제때 들어오고 있는지
  bool prepare_ready = false;   // 준비 자세 값을 읽어 두었는지. 아니면 STAND를 무시한다
  float roll = 0, pitch = 0;    // rad
  std::array<float, 3> gyro{};  // rad/s
};

// 버튼과 로봇 모드를 보고 지금 상태를 정한다.
//   비상 → 힘 없음        로봇이 CUSTOM 모드가 되면
//   힘 없음 → 준비 자세   STAND를 hold_s 동안 누르면
//   어디서든 → 비상       F1을 누르거나, CUSTOM에서 나가거나, 관절 상태가 끊기면
class MotionStateMachine {
 public:
  // hold_s: STAND·WALK를 누르는 시간. 나머지는 WALK가 허락되는 기울기(rad)와 각속도(rad/s)로, 3단계에서 쓴다.
  MotionStateMachine(double hold_s, float upright_rad, float upright_gyro);
  void onButton(Button button, ButtonEvent event, double now);
  MotionState update(const Sensors& sensors, double now);
  MotionState state() const { return state_; }

 private:
  void set(MotionState state);

  MotionState state_ = MotionState::kEmergency;
  bool wait_mode_change_ = true;  // CUSTOM이 아닌 모드를 한 번 볼 때까지 비상에 머문다 (처음 켰을 때, F1을 눌렀을 때)
  HoldDetector stand_;
};
