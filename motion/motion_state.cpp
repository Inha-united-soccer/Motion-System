#include "motion/motion_state.h"

#include <algorithm>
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
      // 준비 자세에서도 넘어짐을 본다. 손으로 기울여 눕혀도 같다.
      if (sensors.fresh && fall_.update(sensors.roll, sensors.pitch, now)) {
        set(MotionState::kFall);
        fall_since_ = now;
        break;
      }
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
      // 넘어진 동안에는 STAND도 WALK도, 일어나기 신호도 듣지 않는다. 시간이 지나면 넘어져 누움이 된다.
      if (now - fall_since_ >= settings_.fall_hold_s) set(MotionState::kFallen);
      break;
    case MotionState::kFallen: {
      // 힘을 뺀 채 누워서 "일어나도 된다"를 기다린다. 일어나기 신호는 이 상태에서만 듣는다.
      const bool lying = std::max(std::fabs(sensors.roll), std::fabs(sensors.pitch)) > settings_.fall_angle_rad;
      if (sensors.fresh) {
        if (lying) upright_since_ = -1;
        else if (upright_since_ < 0) upright_since_ = now;
      }
      // 사람이 일으켜 세웠다. 서 있는 로봇에는 일어나기를 돌리지 않는다. STAND부터 다시 한다.
      if (upright_since_ >= 0 && now - upright_since_ >= settings_.fallen_upright_s) {
        set(MotionState::kLimp);
        break;
      }
      if (getup_tries_ >= settings_.getup_max_tries) {  // 여러 번 실패했다. 사람이 일으켜 세운다
        set(MotionState::kLimp);
        break;
      }
      const bool still = std::fabs(sensors.gyro[0]) < settings_.getup_still_gyro && std::fabs(sensors.gyro[1]) < settings_.getup_still_gyro &&
                         std::fabs(sensors.gyro[2]) < settings_.getup_still_gyro;
      // 신호는 지금 값만 본다. 넘어지기 전에 켜져 있던 것은 기억하지 않는다.
      if (sensors.getup_ready && sensors.fresh && lying && still && (sensors.getup_allowed || sensors.getup_pressed)) {
        const int tries = getup_tries_ + 1;
        set(MotionState::kGetUp);
        getup_tries_ = tries;
      }
      break;
    }
    case MotionState::kGetUp:
      // 시작한 뒤에는 신호가 꺼져도 끝까지 한다. 다 일어나면 준비 자세를 거치지 않고 바로 걷기 정책으로 넘긴다.
      if (sensors.getup_done) {
        set(sensors.policy_ready ? MotionState::kPolicy : MotionState::kLimp);
        getup_tries_ = 0;
      } else if (sensors.getup_failed) {
        const int tries = getup_tries_;
        set(MotionState::kFall);  // 힘을 빼고 fall_hold_s 뒤 다시 넘어져 누움이 된다
        getup_tries_ = tries;
        fall_since_ = now;
      }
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
  upright_since_ = -1;
  // 일어나기 시도 횟수는 넘어짐 ↔ 넘어져 누움 ↔ 일어나기를 오가는 동안에만 이어진다.
  if (state != MotionState::kFall && state != MotionState::kFallen && state != MotionState::kGetUp) getup_tries_ = 0;
}
