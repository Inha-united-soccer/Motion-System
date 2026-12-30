#pragma once

#include <cstdint>

#include "motion/motion_state.h"

// 가상 조작자가 보내는 버튼 상태를 장치의 누름/유지/해제로 바꾼다.
// 계속 눌러도 되는지와 상태 전환 시각은 실물 MotionStateMachine이 판단한다.
class OperatorButtons {
 public:
  void receive(MotionStateMachine& machine, uint8_t value, double t) {
    if (value > 5) return;
    const Button key = value < 2 ? Button::kStand : value < 4 ? Button::kWalk : Button::kF1;
    const bool down = value == 4 || value == 1 || value == 3;
    const int id = static_cast<int>(key);
    if (!down && held_ != id) return;
    if (held_ >= 0 && (held_ != id || t - last_ >= .2)) {
      machine.onButton(static_cast<Button>(held_), ButtonEvent::kPressUp, t);
      held_ = -1;
    }
    const auto event = !down ? ButtonEvent::kPressUp : held_ == id ?
        ButtonEvent::kLongPressHold : ButtonEvent::kPressDown;
    machine.onButton(key, event, t);
    held_ = down ? id : -1;
    last_ = t;
  }

  void expire(MotionStateMachine& machine, double t) {
    if (held_ < 0 || t - last_ < .2) return;
    machine.onButton(static_cast<Button>(held_), ButtonEvent::kPressUp, t);
    held_ = -1;
  }

 private:
  int held_ = -1;
  double last_ = -1;
};
