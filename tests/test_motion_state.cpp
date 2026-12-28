#include <cmath>
#include "motion/motion_state.h"
#include "check.h"
using E = ButtonEvent; using B = Button; using St = MotionState;
static const float D = float(M_PI) / 180.f;
static Sensors ok() { Sensors s; s.mode = RobotMode::kCustom; s.low_state_ok = true; s.prepare_ready = true; s.policy_ready = true; return s; }
static Sensors damping() { Sensors s = ok(); s.mode = RobotMode::kDamping; return s; }
// t에 눌러서 2초 넘게 누르고 있다. 2초가 되는 때에 "누르는 중" 신호가 온다.
static void hold(MotionStateMachine& m, B b, double t) {
  m.onButton(b, E::kPressDown, t); m.onButton(b, E::kLongPressStart, t + 1.5); m.onButton(b, E::kLongPressHold, t + 2);
}
static MotionStateMachine make() { MotionStateMachine m{StateSettings{}}; m.update(damping(), 0); return m; }  // DAMP에서 시작
static MotionStateMachine prepared() {  // 준비 자세
  auto m = make(); m.update(ok(), 0); hold(m, B::kStand, 1); m.update(ok(), 3.01); m.onButton(B::kStand, E::kPressUp, 3.2); return m;
}
static MotionStateMachine walking() {   // 정책 실행
  auto m = prepared(); hold(m, B::kWalk, 5); m.update(ok(), 7.0); m.onButton(B::kWalk, E::kPressUp, 7.2); return m;
}
int main() {
  { MotionStateMachine m{StateSettings{}}; CHECK(m.update(ok(), 0) == St::kEmergency);  // CUSTOM에 남은 채로 다시 켜졌으면 DAMP를 기다린다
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

  // 3단계: WALK, STAND, 넘어짐. 버튼 신호는 시간 순서대로 넣는다.
  { auto m = make(); m.update(ok(), 0); hold(m, B::kWalk, 1); CHECK(m.update(ok(), 9) == St::kLimp); }                      // 준비 자세를 거쳐야 한다
  { auto m = prepared(); m.onButton(B::kWalk, E::kPressDown, 5); m.onButton(B::kWalk, E::kLongPressStart, 6.5);
    CHECK(m.update(ok(), 6.9) == St::kPrepare); m.onButton(B::kWalk, E::kLongPressHold, 7.0); CHECK(m.update(ok(), 7.0) == St::kPolicy); }
  { auto m = prepared(); hold(m, B::kWalk, 5); Sensors s = ok(); s.pitch = 16 * D;
    CHECK(m.update(s, 7.0) == St::kPrepare); CHECK(m.update(ok(), 7.1) == St::kPolicy); }                                   // 누른 채로 똑바로 서면 넘어간다
  { auto m = prepared(); hold(m, B::kWalk, 5); Sensors s = ok(); s.roll = -16 * D; CHECK(m.update(s, 7.0) == St::kPrepare); }
  { auto m = prepared(); hold(m, B::kWalk, 5); Sensors s = ok(); s.gyro[2] = -16 * D; CHECK(m.update(s, 7.0) == St::kPrepare); }
  { auto m = prepared(); hold(m, B::kWalk, 5); Sensors s = ok(); s.policy_ready = false; CHECK(m.update(s, 7.0) == St::kPrepare); }   // 정책 파일이 없으면 WALK를 무시한다
  { auto m = make(); m.update(ok(), 0); m.onButton(B::kStand, E::kPressDown, 1); m.onButton(B::kWalk, E::kPressDown, 2);
    m.onButton(B::kStand, E::kLongPressStart, 2.5); m.onButton(B::kStand, E::kLongPressHold, 3.0); CHECK(m.update(ok(), 3.01) == St::kPrepare);
    m.onButton(B::kWalk, E::kLongPressStart, 3.5); m.onButton(B::kWalk, E::kLongPressHold, 4.0);
    CHECK(m.update(ok(), 4.5) == St::kPrepare); }                                                                           // 준비 자세가 되기 전부터 누르고 있던 WALK
  { auto m = walking(); CHECK(m.state() == St::kPolicy); m.onButton(B::kStand, E::kPressDown, 8); CHECK(m.update(ok(), 8.01) == St::kPrepare);
    m.onButton(B::kStand, E::kPressUp, 8.2); CHECK(m.update(ok(), 9) == St::kPrepare); }                                    // STAND를 누르면 바로 준비 자세
  { auto m = walking(); Sensors s = ok(); s.pitch = 50 * D;
    CHECK(m.update(s, 8.00) == St::kPolicy); CHECK(m.update(s, 8.03) == St::kFall);                                         // 45°를 넘은 채 20 ms
    CHECK(m.update(ok(), 9.9) == St::kFall); CHECK(m.update(ok(), 10.04) == St::kLimp);                                     // 2초 뒤 힘 없음
    hold(m, B::kStand, 11); CHECK(m.update(ok(), 13.01) == St::kPrepare); }                                                 // 일으켜 세운 뒤 STAND부터 다시 한다
  { auto m = walking(); Sensors s = ok(); s.roll = -50 * D; m.update(s, 8.00); CHECK(m.update(s, 8.03) == St::kFall);
    m.onButton(B::kStand, E::kPressDown, 8.1); m.onButton(B::kWalk, E::kPressDown, 8.1); CHECK(m.update(s, 8.2) == St::kFall);   // 넘어진 동안에는 STAND도 WALK도 듣지 않는다
    m.onButton(B::kF1, E::kPressDown, 9.95); CHECK(m.update(s, 9.96) == St::kEmergency); }                                  // F1은 언제나 듣는다
  { auto m = prepared(); Sensors s = ok(); s.roll = 50 * D; m.update(s, 4.0); CHECK(m.update(s, 4.5) == St::kPrepare); }    // 준비 자세에서는 넘어짐을 보지 않는다
  { auto m = walking(); Sensors s = ok(); s.policy_failed = true; CHECK(m.update(s, 8) == St::kLimp); }                     // 정책 계산이 실패하면 힘을 뺀다
  { auto m = walking(); m.onButton(B::kF1, E::kPressDown, 8); CHECK(m.update(ok(), 8.01) == St::kEmergency); }
  { auto m = walking(); CHECK(m.update(damping(), 8) == St::kEmergency); }
  { auto m = walking(); Sensors s = ok(); s.low_state_ok = false; CHECK(m.update(s, 8) == St::kEmergency); }
  { auto m = walking(); Sensors s = ok(); s.pitch = 50 * D; m.update(s, 8.00); m.update(ok(), 8.01); CHECK(m.update(s, 8.02) == St::kPolicy); }   // 한 번 튄 기울기
  { auto m = walking(); Sensors s = ok(); s.pitch = 50 * D; m.update(s, 8.00); m.update(s, 8.03);                           // 넘어진 뒤 다시 걷다가 넘어져도 처음부터 잰다
    m.update(ok(), 10.04); hold(m, B::kStand, 11); m.update(ok(), 13.01); m.onButton(B::kStand, E::kPressUp, 13.2);
    hold(m, B::kWalk, 14); CHECK(m.update(ok(), 16.0) == St::kPolicy); CHECK(m.update(s, 16.01) == St::kPolicy); CHECK(m.update(s, 16.04) == St::kFall); }

  // 검토 M5: 넘어짐은 새로 받은 기울기로만 센다. 관절 상태가 끊긴 동안의 예전 값은 세지 않는다
  { auto m = walking(); Sensors s = ok(); s.pitch = 50 * D; CHECK(m.update(s, 8.00) == St::kPolicy);
    s.fresh = false; CHECK(m.update(s, 8.03) == St::kPolicy); CHECK(m.update(ok(), 8.032) == St::kPolicy);
    s.fresh = true; m.update(s, 8.04); CHECK(m.update(s, 8.07) == St::kFall); }
  // 검토 M7: 정책 실행 중 STAND의 "누름" 신호를 놓쳐도 "길게 누르는 중" 신호로 멈춘다
  { auto m = walking(); m.onButton(B::kStand, E::kLongPressStart, 9.5); CHECK(m.update(ok(), 9.51) == St::kPrepare); }
  { auto m = walking(); m.onButton(B::kStand, E::kLongPressHold, 10); CHECK(m.update(ok(), 10.01) == St::kPrepare);
    m.onButton(B::kStand, E::kLongPressHold, 10.5); CHECK(m.update(ok(), 10.6) == St::kPrepare); }
}
