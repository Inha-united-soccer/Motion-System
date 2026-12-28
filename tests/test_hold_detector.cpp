#include "motion/hold_detector.h"
#include "check.h"
using E = ButtonEvent;
int main() {
  { HoldDetector h(2.0); h.onEvent(E::kPressDown, 1.0); h.onEvent(E::kLongPressStart, 2.5);  // 펌웨어의 "길게"는 1.5초
    CHECK(!h.held(2.9)); CHECK(h.held(3.0)); CHECK(h.held(9.0)); }
  { HoldDetector h(2.0); h.onEvent(E::kPressDown, 1.0); CHECK(!h.held(9.0)); }               // 톡 눌렀는데 "뗐다"는 신호를 놓침
  { HoldDetector h(2.0); h.onEvent(E::kLongPressStart, 1.0); CHECK(!h.held(9.0)); }          // 누르는 신호 없이 "길게"만 옴
  { HoldDetector h(2.0); h.onEvent(E::kPressDown, 1.0); h.onEvent(E::kLongPressStart, 2.5); h.onEvent(E::kPressUp, 2.8);
    CHECK(!h.held(9.0)); }                                                                    // 2초 전에 뗌
  { HoldDetector h(2.0); h.onEvent(E::kPressDown, 1.0); h.onEvent(E::kLongPressStart, 2.5); h.reset(); CHECK(!h.held(9.0));
    h.onEvent(E::kLongPressStart, 9.5); CHECK(!h.held(12.0)); }                               // 잊은 뒤에는 새로 눌러야 한다
  { HoldDetector h(1.0); h.onEvent(E::kPressDown, 1.0); CHECK(!h.held(2.2)); h.onEvent(E::kLongPressStart, 2.5);
    CHECK(h.held(2.5)); }                                                                     // 설정이 1초여도 "길게" 신호는 있어야 한다
}
