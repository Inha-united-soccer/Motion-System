#include "motion/motion_state.h"

MotionStateMachine::MotionStateMachine(double, float, float) {}

void MotionStateMachine::onButton(Button button, ButtonEvent event, double) {
  if (button == Button::kF1 && event == ButtonEvent::kPressDown) {
    // 감시 프로그램이 모드를 DAMP로 바꾸기 전이라도 바로 힘을 뺀다.
    state_ = MotionState::kEmergency;
    wait_mode_change_ = true;
  }
}

MotionState MotionStateMachine::update(const Sensors& sensors, double) {
  // 모드를 못 읽은 것(kUnknown)은 CUSTOM에서 나간 것으로 치지 않는다.
  if (sensors.mode != RobotMode::kCustom && sensors.mode != RobotMode::kUnknown) wait_mode_change_ = false;
  if (sensors.mode != RobotMode::kCustom || !sensors.low_state_ok) {
    state_ = MotionState::kEmergency;
  } else if (state_ == MotionState::kEmergency && !wait_mode_change_) {
    state_ = MotionState::kLimp;
  }
  return state_;
}
