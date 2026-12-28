#include "motion/hold_detector.h"

namespace {
constexpr double kConfirmValid = 1.0;  // "누르는 중" 신호가 이만큼(초) 끊기면 뗀 것으로 본다
}

void HoldDetector::onEvent(ButtonEvent event, double now) {
  switch (event) {
    case ButtonEvent::kPressDown:
      down_ = true;
      confirmed_ = false;
      pressed_at_ = now;
      break;
    case ButtonEvent::kPressUp:
    case ButtonEvent::kLongPressEnd:
      reset();
      break;
    case ButtonEvent::kLongPressStart:
    case ButtonEvent::kLongPressHold:
      if (down_ && now - pressed_at_ >= hold_s_) {
        confirmed_ = true;
        confirmed_at_ = now;
      }
      break;
    default:  // 짧게 눌렀을 때 오는 신호 등은 쓰지 않는다
      break;
  }
}

bool HoldDetector::held(double now) const { return confirmed_ && now - confirmed_at_ < kConfirmValid; }

void HoldDetector::reset() { down_ = confirmed_ = false; }
