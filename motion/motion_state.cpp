#include "motion/motion_state.h"

MotionStateMachine::MotionStateMachine(double hold_s, float, float) : stand_(hold_s) {}

void MotionStateMachine::onButton(Button button, ButtonEvent event, double now) {
  if (button == Button::kF1) {
    if (event == ButtonEvent::kPressDown) {
      // 감시 프로그램이 모드를 DAMP로 바꾸기 전이라도 바로 힘을 뺀다.
      set(MotionState::kEmergency);
      wait_mode_change_ = true;
    }
  } else if (button == Button::kStand) {
    stand_.onEvent(event, now);
  }
}

MotionState MotionStateMachine::update(const Sensors& sensors, double now) {
  // 모드를 못 읽은 것(kUnknown)은 CUSTOM에서 나간 것으로 치지 않는다.
  if (sensors.mode != RobotMode::kCustom && sensors.mode != RobotMode::kUnknown) wait_mode_change_ = false;

  if (sensors.mode != RobotMode::kCustom || !sensors.low_state_ok) {
    set(MotionState::kEmergency);
  } else if (state_ == MotionState::kEmergency) {
    if (!wait_mode_change_) set(MotionState::kLimp);
  } else if (state_ == MotionState::kLimp) {
    if (sensors.prepare_ready && stand_.held(now)) set(MotionState::kPrepare);
  }
  return state_;
}

void MotionStateMachine::set(MotionState state) {
  if (state == state_) return;
  state_ = state;
  stand_.reset();  // 상태가 바뀌기 전부터 누르고 있던 버튼은 잊는다
}
