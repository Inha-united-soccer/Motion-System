#pragma once
#include "common/types.h"

enum class MotionState { kEmergency, kLimp, kPrepare, kPolicy };  // 비상, 힘 없음, 준비 자세, 정책 실행

struct Sensors {
  RobotMode mode = RobotMode::kUnknown;
  bool low_state_ok = false;    // 관절 상태가 제때 들어오고 있는지
  float roll = 0, pitch = 0;    // rad
  std::array<float, 3> gyro{};  // rad/s
};

// 버튼과 로봇 모드를 보고 지금 상태를 정한다.
class MotionStateMachine {
 public:
  // STAND·WALK를 누르는 시간, WALK가 허락되는 기울기(rad)와 각속도(rad/s). 2단계와 3단계에서 쓴다.
  MotionStateMachine(double hold_s, float upright_rad, float upright_gyro);
  void onButton(Button button, ButtonEvent event, double now);
  MotionState update(const Sensors& sensors, double now);
  MotionState state() const { return state_; }

 private:
  MotionState state_ = MotionState::kEmergency;
  bool wait_mode_change_ = true;  // CUSTOM이 아닌 모드를 한 번 볼 때까지 비상에 머문다 (처음 켰을 때, F1을 눌렀을 때)
};
