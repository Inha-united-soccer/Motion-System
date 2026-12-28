#include "motion/motion_state.h"

#include <cmath>

MotionStateMachine::MotionStateMachine(const StateSettings& settings)
    : settings_(settings),
      stand_(settings.hold_s),
      walk_(settings.hold_s),
      fall_(settings.fall_angle_rad, settings.fall_confirm_s) {}

void MotionStateMachine::onButton(Button button, ButtonEvent event, double now) {
  if (button == Button::kF1) {
    if (event == ButtonEvent::kPressDown) {
      // 감시 프로그램이 모드를 DAMP로 바꾸기 전이라도 바로 힘을 뺀다.
      set(MotionState::kEmergency);
      wait_mode_change_ = true;
    }
  } else if (button == Button::kStand) {
    const bool pressing = event == ButtonEvent::kPressDown || event == ButtonEvent::kLongPressStart ||
                          event == ButtonEvent::kLongPressHold;
    if (state_ == MotionState::kPolicy && pressing) {
      // 정책 실행 중에는 누르는 순간 준비 자세로 돌아간다. "누름" 신호를 놓쳐도 누르고 있다는 신호가 오면 멈춘다.
      set(MotionState::kPrepare);
    } else {
      stand_.onEvent(event, now);
    }
  } else if (button == Button::kWalk) {
    walk_.onEvent(event, now);
  }
}

MotionState MotionStateMachine::update(const Sensors& sensors, double now) {
  // 모드를 못 읽은 것(kUnknown)은 CUSTOM에서 나간 것으로 치지 않는다.
  if (sensors.mode != RobotMode::kCustom && sensors.mode != RobotMode::kUnknown) wait_mode_change_ = false;

  if (sensors.mode != RobotMode::kCustom || !sensors.low_state_ok) {
    set(MotionState::kEmergency);
    return state_;
  }
  switch (state_) {
    case MotionState::kEmergency:
      if (!wait_mode_change_) set(MotionState::kLimp);
      break;
    case MotionState::kLimp:
      if (sensors.prepare_ready && stand_.held(now)) set(MotionState::kPrepare);
      break;
    case MotionState::kPrepare: {
      // 똑바로 서서 흔들리지 않을 때만 정책을 켠다.
      const bool upright = std::fabs(sensors.roll) < settings_.upright_rad && std::fabs(sensors.pitch) < settings_.upright_rad &&
                           std::fabs(sensors.gyro[0]) < settings_.upright_gyro &&
                           std::fabs(sensors.gyro[1]) < settings_.upright_gyro &&
                           std::fabs(sensors.gyro[2]) < settings_.upright_gyro;
      if (sensors.policy_ready && upright && walk_.held(now)) set(MotionState::kPolicy);
      break;
    }
    case MotionState::kPolicy:
      if (sensors.policy_failed) {
        set(MotionState::kLimp);
      } else if (sensors.fresh && fall_.update(sensors.roll, sensors.pitch, now)) {  // 예전 기울기는 세지 않는다
        set(MotionState::kFall);
        fall_since_ = now;
      }
      break;
    case MotionState::kFall:
      // 넘어진 동안에는 STAND도 WALK도 듣지 않는다. 시간이 지나면 힘 없음이 되고, 사람이 일으켜 세운 뒤 STAND부터 다시 한다.
      if (now - fall_since_ >= settings_.fall_hold_s) set(MotionState::kLimp);
      break;
  }
  return state_;
}

void MotionStateMachine::set(MotionState state) {
  if (state == state_) return;
  state_ = state;
  // 상태가 바뀌기 전부터 누르고 있던 버튼과 기울어 있던 시간은 잊는다.
  stand_.reset();
  walk_.reset();
  fall_.reset();
}
