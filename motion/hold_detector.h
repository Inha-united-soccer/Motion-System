#pragma once
#include "common/types.h"

// 버튼 하나를 정해진 시간만큼 누르고 있는지 본다.
//
// 펌웨어는 버튼을 길게 누르면 "길게 시작" 신호를, 그 뒤로 누르고 있는 동안 0.5초쯤마다 "누르는 중" 신호를 보낸다.
// 누른 지 hold_s가 지난 뒤에 이 신호가 와야 눌린 것으로 본다. "지금도 누르고 있다"는 증거가 있어야 한다는 뜻이다.
// 그래서 "뗐다"는 신호가 사라져도, 실제로 손을 뗐다면 눌린 것으로 보지 않는다.
// 신호가 0.5초쯤마다 오기 때문에 hold_s가 2초이면 실제로는 2~2.5초에 눌린 것이 된다.
class HoldDetector {
 public:
  explicit HoldDetector(double hold_s) : hold_s_(hold_s) {}

  void onEvent(ButtonEvent event, double now);
  bool held(double now) const;
  void reset();  // 지금 누르고 있는 것은 잊는다. 뗐다가 다시 눌러야 한다

 private:
  double hold_s_;
  double pressed_at_ = 0;
  double confirmed_at_ = 0;  // hold_s가 지난 뒤 "누르고 있다"는 신호를 마지막으로 받은 시각
  bool down_ = false;        // 누르는 신호를 받았고 아직 떼지 않음
  bool confirmed_ = false;
};
