#include <cmath>
#include "motion/motion_state.h"
#include "check.h"
using E = ButtonEvent; using B = Button; using St = MotionState;
static const float D = float(M_PI) / 180.f;
static Sensors ok() { Sensors s; s.mode = RobotMode::kCustom; s.low_state_ok = true; s.prepare_ready = true; return s; }
static Sensors damping() { Sensors s = ok(); s.mode = RobotMode::kDamping; return s; }
// t에 눌러서 2초 넘게 누르고 있다. 2초가 되는 때에 "누르는 중" 신호가 온다.
static void hold(MotionStateMachine& m, B b, double t) {
  m.onButton(b, E::kPressDown, t); m.onButton(b, E::kLongPressStart, t + 1.5); m.onButton(b, E::kLongPressHold, t + 2);
}
static MotionStateMachine make() { MotionStateMachine m{2.0, 15 * D, 15 * D}; m.update(damping(), 0); return m; }  // DAMP에서 시작
int main() {
  { MotionStateMachine m{2.0, 15 * D, 15 * D}; CHECK(m.update(ok(), 0) == St::kEmergency);  // CUSTOM에 남은 채로 다시 켜졌으면 DAMP를 기다린다
    m.update(damping(), 1); CHECK(m.update(ok(), 2) == St::kLimp); }
  { auto m = make(); CHECK(m.update(damping(), 0) == St::kEmergency); CHECK(m.update(ok(), 1) == St::kLimp); }
  { auto m = make(); m.update(ok(), 0); m.onButton(B::kF1, E::kPressDown, 1);
    CHECK(m.update(ok(), 1.01) == St::kEmergency);                                // 모드가 아직 CUSTOM이어도 바로 비상
    m.update(damping(), 1.1); CHECK(m.update(ok(), 5) == St::kLimp); }
  { auto m = make(); m.update(ok(), 0); Sensors s = ok(); s.low_state_ok = false;
    CHECK(m.update(s, 1) == St::kEmergency); CHECK(m.update(ok(), 1.1) == St::kLimp); }
  { auto m = make(); m.update(ok(), 0); m.onButton(B::kF1, E::kPressDown, 1); Sensors s = ok(); s.mode = RobotMode::kUnknown;
    m.update(s, 2); CHECK(m.update(ok(), 3) == St::kEmergency); }                  // 모드를 못 읽은 것은 DAMP를 본 것이 아니다
  { auto m = make(); m.update(ok(), 0); m.onButton(B::kStand, E::kPressDown, 1); m.onButton(B::kStand, E::kLongPressStart, 2.5);
    CHECK(m.update(ok(), 2.9) == St::kLimp); CHECK(m.update(ok(), 3.0) == St::kLimp);  // 2초가 돼도 "누르는 중" 신호가 와야 한다
    m.onButton(B::kStand, E::kLongPressHold, 3.01); CHECK(m.update(ok(), 3.01) == St::kPrepare); }
  { auto m = make(); m.update(ok(), 0); m.onButton(B::kStand, E::kPressDown, 1); m.onButton(B::kStand, E::kLongPressStart, 2.5);
    CHECK(m.update(ok(), 9) == St::kLimp); }                                      // 1.6초쯤에 뗐는데 "뗐다"는 신호를 모두 놓침
  { auto m = make(); m.update(ok(), 0); m.onButton(B::kStand, E::kPressDown, 1);
    CHECK(m.update(ok(), 9) == St::kLimp); }                                      // 톡 눌렀는데 "뗐다"는 신호를 놓침
  { auto m = make(); m.update(damping(), 0); hold(m, B::kStand, 1); m.update(ok(), 2);
    CHECK(m.update(ok(), 9) == St::kLimp); }                                      // 힘 없음이 되기 전부터 누르고 있던 것
  { auto m = make(); m.update(ok(), 0); hold(m, B::kStand, 1); m.update(ok(), 3); m.onButton(B::kF1, E::kPressDown, 4);
    CHECK(m.update(ok(), 4.01) == St::kEmergency); }
  { auto m = make(); m.update(ok(), 0); hold(m, B::kStand, 1); Sensors s = ok(); s.prepare_ready = false;
    CHECK(m.update(s, 3.0) == St::kLimp); }                                       // 자세 파일을 못 읽었으면 STAND를 무시한다
  { auto m = make(); hold(m, B::kStand, 1); m.update(damping(), 3.1); CHECK(m.update(ok(), 3.2) == St::kLimp);
    m.onButton(B::kStand, E::kLongPressHold, 3.5); CHECK(m.update(ok(), 3.6) == St::kLimp); }  // 비상에서 다 누른 것은 힘 없음이 된 뒤에도 무효
  { auto m = make(); m.update(ok(), 0); hold(m, B::kStand, 1); m.update(ok(), 3.5); m.onButton(B::kStand, E::kPressUp, 4);
    Sensors s = ok(); s.low_state_ok = false; CHECK(m.update(s, 5) == St::kEmergency);
    Sensors d = damping(); m.update(d, 6); CHECK(m.update(ok(), 7) == St::kLimp); }   // 비상에서 돌아오면 준비 자세가 아니라 힘 없음
  { auto m = make(); m.update(ok(), 0); hold(m, B::kWalk, 1); CHECK(m.update(ok(), 9) == St::kLimp); }  // WALK는 아직 아무 일도 하지 않는다
}
