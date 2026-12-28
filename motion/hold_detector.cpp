#include "motion/hold_detector.h"

void HoldDetector::onEvent(ButtonEvent event, double now) {
  if (event == ButtonEvent::kPressDown) {
    down_ = true;
    long_ = false;
    pressed_at_ = now;
  } else if (event == ButtonEvent::kPressUp) {
    reset();
  } else if (event == ButtonEvent::kLongPressStart && down_) {
    long_ = true;
  }
}

bool HoldDetector::held(double now) const { return down_ && long_ && now - pressed_at_ >= hold_s_; }

void HoldDetector::reset() { down_ = long_ = false; }
