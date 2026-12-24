#include <cmath>
#include "motion/motion_state.h"
#include "check.h"
using E = ButtonEvent; using B = Button; using St = MotionState;
static const float D = float(M_PI) / 180.f;
static Sensors ok() { Sensors s; s.mode = RobotMode::kCustom; s.low_state_ok = true; return s; }
static Sensors damping() { Sensors s = ok(); s.mode = RobotMode::kDamping; return s; }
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
}
