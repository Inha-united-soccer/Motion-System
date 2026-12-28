#include "motion/hold_detector.h"
#include "check.h"
using E = ButtonEvent;
// 로봇에서 잰 대로 신호를 보낸다: 누름, 1.53초에 "길게 시작", 그 뒤 0.48초마다 "누르는 중".
// until까지 누르고 있다. released가 참이면 그때 "길게 끝"과 "뗌"도 보낸다.
static void press(HoldDetector& h, double t, double until, bool released) {
  h.onEvent(E::kPressDown, t);
  if (until >= t + 1.53) h.onEvent(E::kLongPressStart, t + 1.53);
  for (double hold = t + 2.01; hold <= until; hold += 0.48) h.onEvent(E::kLongPressHold, hold);
  if (released) { h.onEvent(E::kLongPressEnd, until); h.onEvent(E::kPressUp, until); }
}
int main() {
  { HoldDetector h(2.0); press(h, 10, 13, false);
    HoldDetector g(2.0); g.onEvent(E::kPressDown, 10); g.onEvent(E::kLongPressStart, 11.53);
    CHECK(!g.held(11.9) && !g.held(12.0));                        // 2초가 지나도 "누르는 중" 신호가 와야 한다
    g.onEvent(E::kLongPressHold, 12.01); CHECK(g.held(12.01));
    CHECK(h.held(13.0)); }
  { HoldDetector h(2.0); h.onEvent(E::kPressDown, 10); CHECK(!h.held(19)); }                   // 톡 눌렀는데 "뗐다"는 신호를 놓침
  { HoldDetector h(2.0); press(h, 10, 11.6, false); CHECK(!h.held(12.0) && !h.held(12.5) && !h.held(19)); }  // 1.6초에 뗐는데 신호를 모두 놓침
  { HoldDetector h(2.0); h.onEvent(E::kPressDown, 10); h.onEvent(E::kLongPressStart, 11.53); h.onEvent(E::kLongPressEnd, 11.6);
    h.onEvent(E::kLongPressHold, 12.01); CHECK(!h.held(12.01)); }                                // "길게 끝"만 와도 뗀 것이다
  { HoldDetector h(2.0); press(h, 10, 12.1, false); CHECK(h.held(12.1)); CHECK(!h.held(13.2)); } // 신호가 끊기면 1초 뒤에는 눌린 것으로 보지 않는다
  { HoldDetector h(2.0); h.onEvent(E::kLongPressStart, 11.53); h.onEvent(E::kLongPressHold, 12.01); CHECK(!h.held(12.01)); }  // 누르는 신호 없이 옴
  { HoldDetector h(2.0); press(h, 10, 12.1, false); h.onEvent(E::kPressDown, 12.2); CHECK(!h.held(12.3)); }  // 새로 누르면 처음부터 다시 잰다
  { HoldDetector h(2.0); press(h, 10, 12.1, false); h.reset(); CHECK(!h.held(12.1));
    h.onEvent(E::kLongPressHold, 12.49); CHECK(!h.held(12.49)); }                                // 잊은 뒤에는 새로 눌러야 한다
  { HoldDetector h(1.0); h.onEvent(E::kPressDown, 10); CHECK(!h.held(11.2)); h.onEvent(E::kLongPressStart, 11.53);
    CHECK(h.held(11.53)); }                                                                      // 설정이 1초이면 "길게 시작"에서 바로
}
