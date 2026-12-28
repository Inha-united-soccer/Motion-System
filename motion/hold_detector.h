#pragma once
#include "common/types.h"

// 버튼 하나를 정해진 시간만큼 누르고 있는지 본다.
// 누른 지 hold_s가 지났고, 펌웨어의 "길게 누름" 신호(LONG_PRESS_START)도 받았을 때만 눌린 것으로 본다.
// 그래서 톡 눌렀는데 "뗐다"는 신호가 사라져도 눌린 것으로 보지 않는다.
class HoldDetector {
 public:
  explicit HoldDetector(double hold_s) : hold_s_(hold_s) {}

  void onEvent(ButtonEvent event, double now);
  bool held(double now) const;
  void reset();  // 지금 누르고 있는 것은 잊는다. 뗐다가 다시 눌러야 한다

 private:
  double hold_s_;
  double pressed_at_ = 0;
  bool down_ = false;  // 누르는 신호를 받았고 아직 떼지 않음
  bool long_ = false;  // 그 뒤 "길게 누름" 신호도 받음
};
