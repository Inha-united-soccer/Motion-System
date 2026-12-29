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
// 일어나기를 시작하기 전의 "멈춤이 이어져야 하는 시간"은 0으로 둔다. 그 규칙은 맨 아래에서 기본값(0.5초)으로 따로 본다.
static StateSettings base() { StateSettings s; s.getup_still_s = 0; return s; }
static MotionStateMachine make() { MotionStateMachine m{base()}; m.update(damping(), 0); return m; }  // DAMP에서 시작
static MotionStateMachine prepared() {  // 준비 자세
  auto m = make(); m.update(ok(), 0); hold(m, B::kStand, 1); m.update(ok(), 3.01); m.onButton(B::kStand, E::kPressUp, 3.2); return m;
}
static MotionStateMachine walking() {   // 정책 실행
  auto m = prepared(); hold(m, B::kWalk, 5); m.update(ok(), 7.0); m.onButton(B::kWalk, E::kPressUp, 7.2); return m;
}
// ---- 넘어진 뒤 일어나기 ----
static Sensors lying() { Sensors s = ok(); s.pitch = 90 * D; s.getup_ready = true; return s; }       // 엎드려서 멈춰 있다
static Sensors allowed() { Sensors s = lying(); s.getup_allowed = true; return s; }                  // BT가 일어나도 된다고 한다
static MotionStateMachine fallen() {  // 정책 실행 중 넘어져 2초가 지났다. 넘어져 누움. 지금은 10.04초
  auto m = walking(); m.update(lying(), 8.00); m.update(lying(), 8.03); m.update(lying(), 10.04); return m;
}
static MotionStateMachine rising() { auto m = fallen(); m.update(allowed(), 10.1); return m; }      // 일어나기 (첫 번째 시도)
// 일어나기가 실패해 다시 넘어져 누움이 될 때까지. t에 실패하고 t + 2.01에 넘어져 누움이 된다
static void fail(MotionStateMachine& m, double t) { Sensors s = lying(); s.getup_failed = true; m.update(s, t); m.update(lying(), t + 2.01); }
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
    CHECK(m.update(ok(), 9.9) == St::kFall); CHECK(m.update(ok(), 10.04) == St::kFallen);                                   // 2초 뒤 넘어져 누움
    CHECK(m.update(ok(), 10.05) == St::kFallen); CHECK(m.update(ok(), 11.0) == St::kFallen); CHECK(m.update(ok(), 11.06) == St::kLimp);   // 사람이 일으켜 세워 1초 지나면 힘 없음
    hold(m, B::kStand, 12); CHECK(m.update(ok(), 14.01) == St::kPrepare); }                                                 // 그 뒤 STAND부터 다시 한다
  { auto m = walking(); Sensors s = ok(); s.roll = -50 * D; m.update(s, 8.00); CHECK(m.update(s, 8.03) == St::kFall);
    m.onButton(B::kStand, E::kPressDown, 8.1); m.onButton(B::kWalk, E::kPressDown, 8.1); CHECK(m.update(s, 8.2) == St::kFall);   // 넘어진 동안에는 STAND도 WALK도 듣지 않는다
    m.onButton(B::kF1, E::kPressDown, 9.95); CHECK(m.update(s, 9.96) == St::kEmergency); }                                  // F1은 언제나 듣는다
  { auto m = prepared(); Sensors s = ok(); s.roll = 50 * D; CHECK(m.update(s, 4.0) == St::kPrepare); CHECK(m.update(s, 4.03) == St::kFall);   // 준비 자세에서도 넘어짐을 본다
    CHECK(m.update(s, 6.0) == St::kFall); CHECK(m.update(s, 6.04) == St::kFallen); }
  { auto m = prepared(); Sensors s = ok(); s.roll = 44 * D; m.update(s, 4.0); CHECK(m.update(s, 5.0) == St::kPrepare); }    // 45° 안쪽이면 준비 자세 그대로
  { auto m = walking(); Sensors s = ok(); s.policy_failed = true; CHECK(m.update(s, 8) == St::kLimp); }                     // 정책 계산이 실패하면 힘을 뺀다
  { auto m = walking(); m.onButton(B::kF1, E::kPressDown, 8); CHECK(m.update(ok(), 8.01) == St::kEmergency); }
  { auto m = walking(); CHECK(m.update(damping(), 8) == St::kEmergency); }
  { auto m = walking(); Sensors s = ok(); s.low_state_ok = false; CHECK(m.update(s, 8) == St::kEmergency); }
  { auto m = walking(); Sensors s = ok(); s.pitch = 50 * D; m.update(s, 8.00); m.update(ok(), 8.01); CHECK(m.update(s, 8.02) == St::kPolicy); }   // 한 번 튄 기울기
  { auto m = walking(); Sensors s = ok(); s.pitch = 50 * D; m.update(s, 8.00); m.update(s, 8.03);                           // 넘어진 뒤 다시 걷다가 넘어져도 처음부터 잰다
    m.update(ok(), 10.04); m.update(ok(), 10.05); CHECK(m.update(ok(), 11.06) == St::kLimp); hold(m, B::kStand, 12); m.update(ok(), 14.01); m.onButton(B::kStand, E::kPressUp, 14.2);
    hold(m, B::kWalk, 15); CHECK(m.update(ok(), 17.0) == St::kPolicy); CHECK(m.update(s, 17.01) == St::kPolicy); CHECK(m.update(s, 17.04) == St::kFall); }

  // 검토 M5: 넘어짐은 새로 받은 기울기로만 센다. 관절 상태가 끊긴 동안의 예전 값은 세지 않는다
  { auto m = walking(); Sensors s = ok(); s.pitch = 50 * D; CHECK(m.update(s, 8.00) == St::kPolicy);
    s.fresh = false; CHECK(m.update(s, 8.03) == St::kPolicy); CHECK(m.update(ok(), 8.032) == St::kPolicy);
    s.fresh = true; m.update(s, 8.04); CHECK(m.update(s, 8.07) == St::kFall); }
  // 검토 M7: 정책 실행 중 STAND의 "누름" 신호를 놓쳐도 "길게 누르는 중" 신호로 멈춘다
  { auto m = walking(); m.onButton(B::kStand, E::kLongPressStart, 9.5); CHECK(m.update(ok(), 9.51) == St::kPrepare); }
  { auto m = walking(); m.onButton(B::kStand, E::kLongPressHold, 10); CHECK(m.update(ok(), 10.01) == St::kPrepare);
    m.onButton(B::kStand, E::kLongPressHold, 10.5); CHECK(m.update(ok(), 10.6) == St::kPrepare); }
  // ---- 넘어진 뒤 일어나기 (엮는 규칙) ----
  //  1. 정책 실행에서 넘어지면 2초 뒤 넘어져 누움이다
  { auto m = fallen(); CHECK(m.state() == St::kFallen); }
  //  3. 신호가 없으면 계속 누워 있다
  { auto m = fallen(); CHECK(m.update(lying(), 11) == St::kFallen); CHECK(m.update(lying(), 60) == St::kFallen); }
  //  4. BT의 허락이 있고, 누워서 멈춰 있고, 정책 파일이 있으면 일어나기를 시작한다
  { auto m = fallen(); CHECK(m.update(allowed(), 10.1) == St::kGetUp); }
  //  5. 조이스틱 rb를 누른 순간에도 시작한다
  { auto m = fallen(); Sensors s = lying(); s.getup_pressed = true; CHECK(m.update(s, 10.1) == St::kGetUp); }
  //  6. 몸이 아직 움직이면 시작하지 않는다. 멈추면 시작한다
  { auto m = fallen(); Sensors s = allowed(); s.gyro = {0, 20 * D, 0}; CHECK(m.update(s, 10.1) == St::kFallen);
    s.gyro = {0, 0, -16 * D}; CHECK(m.update(s, 10.2) == St::kFallen);
    s.gyro = {14 * D, 14 * D, 14 * D}; CHECK(m.update(s, 10.3) == St::kGetUp); }
  //  7. 일어나기 정책 파일이 없으면 신호가 있어도 누워 있다
  { auto m = fallen(); Sensors s = allowed(); s.getup_ready = false; s.getup_pressed = true; CHECK(m.update(s, 10.1) == St::kFallen); }
  //  8. 일어나기를 시작한 뒤에는 신호가 꺼져도 계속한다. STAND와 WALK도 듣지 않는다
  { auto m = rising(); CHECK(m.update(lying(), 10.2) == St::kGetUp); CHECK(m.update(lying(), 12) == St::kGetUp);
    hold(m, B::kStand, 12); CHECK(m.update(lying(), 14.1) == St::kGetUp); hold(m, B::kWalk, 14.2); CHECK(m.update(ok(), 16.3) == St::kGetUp); }
  //  9. 다 일어나면 걷기 정책으로 간다. 걷기 정책 파일이 없으면 힘 없음이다
  { auto m = rising(); Sensors s = ok(); s.getup_done = true; CHECK(m.update(s, 12) == St::kPolicy); }
  { auto m = rising(); Sensors s = ok(); s.getup_done = true; s.policy_ready = false; CHECK(m.update(s, 12) == St::kLimp); }
  // 10. 실패하면 힘을 빼고(넘어짐) 2초 뒤 다시 누운 상태가 된다. 세 번 실패하면 힘 없음이다
  { auto m = rising(); Sensors s = lying(); s.getup_failed = true; CHECK(m.update(s, 13.1) == St::kFall);
    CHECK(m.update(allowed(), 15.0) == St::kFall); CHECK(m.update(allowed(), 15.11) == St::kFallen);
    CHECK(m.update(allowed(), 15.2) == St::kGetUp);                                   // 두 번째 시도
    fail(m, 18.2); CHECK(m.state() == St::kFallen); CHECK(m.update(allowed(), 20.3) == St::kGetUp);   // 세 번째 시도
    fail(m, 23.3); CHECK(m.state() == St::kFallen);
    CHECK(m.update(allowed(), 25.4) == St::kLimp);                                    // 네 번째는 하지 않는다
    CHECK(m.update(allowed(), 30) == St::kLimp); }
  // 11. 일어나는 도중 F1 → 비상
  { auto m = rising(); m.onButton(B::kF1, E::kPressDown, 11); CHECK(m.update(lying(), 11.01) == St::kEmergency); }
  // 12. (검토할 것 2) 일어나는 도중 관절 상태가 끊기면 비상이고, 돌아오면 힘 없음이다. 넘어져 누움으로 돌아가지 않는다
  { auto m = rising(); Sensors s = lying(); s.low_state_ok = false; CHECK(m.update(s, 11) == St::kEmergency);
    CHECK(m.update(allowed(), 11.2) == St::kLimp); CHECK(m.update(allowed(), 20) == St::kLimp);   // 누워 있고 신호가 있어도 그대로
    // 그 뒤 다시 걷다가 넘어지면 세 번을 새로 센다
    hold(m, B::kStand, 21); m.update(ok(), 23.01); m.onButton(B::kStand, E::kPressUp, 23.2);
    hold(m, B::kWalk, 24); CHECK(m.update(ok(), 26.0) == St::kPolicy); m.onButton(B::kWalk, E::kPressUp, 26.2);
    m.update(lying(), 27.00); m.update(lying(), 27.03); CHECK(m.update(lying(), 29.04) == St::kFallen);
    CHECK(m.update(allowed(), 29.1) == St::kGetUp); fail(m, 32); CHECK(m.update(allowed(), 34.1) == St::kGetUp);
    fail(m, 37); CHECK(m.update(allowed(), 39.1) == St::kGetUp); fail(m, 42); CHECK(m.update(allowed(), 44.1) == St::kLimp); }
  // 13. 누운 로봇을 사람이 일으켜 세워 1초가 지나면 힘 없음이다. 서 있는 로봇에는 일어나기를 시작하지 않는다
  { auto m = fallen(); Sensors up = ok(); up.pitch = 10 * D; up.getup_ready = true; up.getup_allowed = true; up.getup_pressed = true;
    CHECK(m.update(up, 10.1) == St::kFallen); CHECK(m.update(up, 11.0) == St::kFallen); CHECK(m.update(up, 11.11) == St::kLimp); }
  { auto m = fallen(); Sensors up = ok(); up.getup_ready = true;
    m.update(up, 10.1); m.update(up, 11.0); CHECK(m.update(lying(), 11.05) == St::kFallen);          // 0.9초 서 있다가 다시 누움
    CHECK(m.update(up, 11.1) == St::kFallen); CHECK(m.update(up, 12.0) == St::kFallen); CHECK(m.update(up, 12.11) == St::kLimp); }
  // 14. 넘어지지 않았으면 신호가 있어도 아무 일도 없다
  { auto m = walking(); Sensors s = ok(); s.getup_ready = true; s.getup_allowed = true; s.getup_pressed = true;
    CHECK(m.update(s, 8) == St::kPolicy); CHECK(m.update(s, 20) == St::kPolicy); }
  { auto m = prepared(); Sensors s = ok(); s.getup_ready = true; s.getup_allowed = true; s.getup_pressed = true;
    CHECK(m.update(s, 4) == St::kPrepare); CHECK(m.update(s, 20) == St::kPrepare); }
  // 15. 힘 없음에서 손으로 눕혀 놓기만 한 것은 넘어진 것이 아니다. 신호가 있어도 일어나지 않는다
  { auto m = make(); m.update(ok(), 0); Sensors s = allowed(); s.getup_pressed = true;
    CHECK(m.update(s, 1) == St::kLimp); CHECK(m.update(s, 10) == St::kLimp); }
  // 16. 넘어진 직후 2초 동안은 신호가 있어도 시작하지 않는다
  { auto m = walking(); Sensors s = allowed(); s.getup_pressed = true; m.update(s, 8.00); CHECK(m.update(s, 8.03) == St::kFall);
    CHECK(m.update(s, 9.0) == St::kFall); CHECK(m.update(s, 10.0) == St::kFall);
    CHECK(m.update(s, 10.04) == St::kFallen); CHECK(m.update(s, 10.05) == St::kGetUp); }
  // 17. (검토할 것 5) 성공한 뒤 다시 넘어지면 다시 세 번까지 시도한다
  { auto m = rising(); fail(m, 13); CHECK(m.update(allowed(), 15.1) == St::kGetUp);        // 두 번째 시도에서
    Sensors done = ok(); done.getup_done = true; CHECK(m.update(done, 17) == St::kPolicy);  // 성공
    m.update(lying(), 18.00); m.update(lying(), 18.03); CHECK(m.update(lying(), 20.04) == St::kFallen);
    CHECK(m.update(allowed(), 20.1) == St::kGetUp); fail(m, 23); CHECK(m.update(allowed(), 25.1) == St::kGetUp);
    fail(m, 28); CHECK(m.update(allowed(), 30.1) == St::kGetUp); fail(m, 33); CHECK(m.update(allowed(), 35.1) == St::kLimp); }
  // 기울기를 새로 받지 못한 때(fresh 아님)에는 시작하지 않는다
  { auto m = fallen(); Sensors s = allowed(); s.fresh = false; CHECK(m.update(s, 10.1) == St::kFallen); s.fresh = true; CHECK(m.update(s, 10.2) == St::kGetUp); }
  // 설정을 따른다: 시도 횟수 1, 멈춤 기준 5°/s, 세워 둔 시간 0.5초
  { StateSettings st = base(); st.getup_max_tries = 1; MotionStateMachine m{st}; m.update(damping(), 0); m.update(ok(), 0);
    hold(m, B::kStand, 1); m.update(ok(), 3.01); m.onButton(B::kStand, E::kPressUp, 3.2); hold(m, B::kWalk, 5); m.update(ok(), 7.0);
    m.update(lying(), 8.00); m.update(lying(), 8.03); m.update(lying(), 10.04); CHECK(m.update(allowed(), 10.1) == St::kGetUp);
    fail(m, 13); CHECK(m.update(allowed(), 15.1) == St::kLimp); }
  { StateSettings st = base(); st.getup_still_gyro = 5 * D; st.fallen_upright_s = 0.5; MotionStateMachine m{st}; m.update(damping(), 0); m.update(ok(), 0);
    hold(m, B::kStand, 1); m.update(ok(), 3.01); m.onButton(B::kStand, E::kPressUp, 3.2); hold(m, B::kWalk, 5); m.update(ok(), 7.0);
    m.update(lying(), 8.00); m.update(lying(), 8.03); m.update(lying(), 10.04);
    Sensors s = allowed(); s.gyro = {6 * D, 0, 0}; CHECK(m.update(s, 10.1) == St::kFallen);
    Sensors up = ok(); m.update(up, 10.2); CHECK(m.update(up, 10.6) == St::kFallen); CHECK(m.update(up, 10.71) == St::kLimp); }
  // ---- 검토 C1: 일어나기는 누워서 멈춘 것이 0.5초 이어진 뒤에만 시작한다 (기본 설정) ----
  // 넘어진 뒤의 2초는 45°를 넘은 때부터 세므로, 사람이 로봇을 든 채 눕히는 중에 지나갈 수 있다. 멈춤을 한 번만 보면 내려놓기도 전에 시작한다.
  auto down = []() {   // 기본 설정으로 넘어져 누움까지. 지금은 10.04초
    MotionStateMachine m{StateSettings{}}; m.update(damping(), 0); m.update(ok(), 0);
    hold(m, B::kStand, 1); m.update(ok(), 3.01); m.onButton(B::kStand, E::kPressUp, 3.2); hold(m, B::kWalk, 5); m.update(ok(), 7.0); m.onButton(B::kWalk, E::kPressUp, 7.2);
    m.update(lying(), 8.00); m.update(lying(), 8.03); m.update(lying(), 10.04); return m; };
  { auto m = down(); CHECK(m.state() == St::kFallen);
    CHECK(m.update(allowed(), 10.05) == St::kFallen);                    // 여기서부터 멈춤을 센다
    CHECK(m.update(allowed(), 10.30) == St::kFallen); CHECK(m.update(allowed(), 10.54) == St::kFallen);
    CHECK(m.update(allowed(), 10.56) == St::kGetUp); }                   // 0.5초가 이어졌다
  { auto m = down(); Sensors move = allowed(); move.gyro = {0, 80 * D, 0};   // 내려놓는 중: 계속 움직이다가 한 번만 느려짐
    for (double t = 10.05; t < 12.0; t += 0.05) CHECK(m.update(move, t) == St::kFallen);
    Sensors slow = allowed(); slow.gyro = {0, 10 * D, 0}; CHECK(m.update(slow, 12.0) == St::kFallen);
    CHECK(m.update(move, 12.002) == St::kFallen); CHECK(m.update(allowed(), 12.3) == St::kFallen);   // 다시 처음부터 센다
    CHECK(m.update(allowed(), 12.79) == St::kFallen); CHECK(m.update(allowed(), 12.81) == St::kGetUp); }
  { auto m = down(); m.update(allowed(), 10.05); m.update(allowed(), 10.4);                            // 0.35초 멈췄다가 움직임 → 다시 0.5초
    Sensors move = allowed(); move.gyro = {20 * D, 0, 0}; CHECK(m.update(move, 10.45) == St::kFallen);
    CHECK(m.update(allowed(), 10.5) == St::kFallen); CHECK(m.update(allowed(), 10.99) == St::kFallen); CHECK(m.update(allowed(), 11.01) == St::kGetUp); }
  { auto m = down(); m.update(allowed(), 10.05); Sensors up = ok(); up.getup_ready = true; up.getup_allowed = true;   // 멈춰 있어도 누워 있지 않으면 세지 않는다
    CHECK(m.update(up, 10.3) == St::kFallen); CHECK(m.update(allowed(), 10.6) == St::kFallen);          // 다시 누운 때(10.6)부터
    CHECK(m.update(allowed(), 11.09) == St::kFallen); CHECK(m.update(allowed(), 11.11) == St::kGetUp); }
  { auto m = down(); m.update(lying(), 10.05); Sensors stale = allowed(); stale.fresh = false;         // 새로 받지 못한 기울기로는 시작하지 않는다
    CHECK(m.update(stale, 10.7) == St::kFallen); CHECK(m.update(allowed(), 10.71) == St::kGetUp); }
  // rb는 넘어져 누운 동안 한 번 누르면 기억한다. 멈춤 0.5초가 차기 전에 눌러도 다시 누를 필요가 없다
  { auto m = down(); m.update(lying(), 10.05); Sensors press = lying(); press.getup_pressed = true;
    CHECK(m.update(press, 10.1) == St::kFallen); CHECK(m.update(lying(), 10.3) == St::kFallen);
    CHECK(m.update(lying(), 10.54) == St::kFallen); CHECK(m.update(lying(), 10.56) == St::kGetUp); }
  // 기억한 rb는 넘어져 누움에서 나가면 잊는다: 사람이 세워 힘 없음이 된 뒤 다시 넘어져도 새로 눌러야 한다
  { auto m = down(); Sensors press = lying(); press.getup_pressed = true; press.gyro = {0, 30 * D, 0};
    m.update(press, 10.05); Sensors up = ok(); up.getup_ready = true;
    m.update(up, 10.1); CHECK(m.update(up, 11.11) == St::kLimp);
    hold(m, B::kStand, 12); m.update(ok(), 14.01); m.onButton(B::kStand, E::kPressUp, 14.2);
    m.update(lying(), 15.00); m.update(lying(), 15.03); m.update(lying(), 17.04); m.update(lying(), 17.05);
    CHECK(m.update(lying(), 18.0) == St::kFallen); CHECK(m.update(lying(), 30) == St::kFallen); }
  // 넘어짐의 2초 동안 누른 rb는 기억하지 않는다
  { MotionStateMachine w{StateSettings{}}; w.update(damping(), 0); w.update(ok(), 0);
    hold(w, B::kStand, 1); w.update(ok(), 3.01); w.onButton(B::kStand, E::kPressUp, 3.2); hold(w, B::kWalk, 5); w.update(ok(), 7.0);
    Sensors press = lying(); press.getup_pressed = true; w.update(lying(), 8.00); w.update(lying(), 8.03); CHECK(w.update(press, 9.0) == St::kFall);
    w.update(lying(), 10.04); w.update(lying(), 10.05); CHECK(w.update(lying(), 11.0) == St::kFallen); }

  // ---- 검토 I2: 힘 없음에서 누워 있으면 STAND를 듣지 않는다 ----
  // 듣는다면 준비 자세 → (45°를 넘으므로) 넘어짐 → 넘어져 누움이 되어, 손으로 눕혀 둔 로봇이 신호에 일어난다. 그때 사람 손은 로봇의 버튼 위에 있다.
  { auto m = make(); m.update(ok(), 0); Sensors s = allowed(); s.getup_pressed = true;                  // 힘 없음, 누워 있음
    hold(m, B::kStand, 1); CHECK(m.update(s, 3.01) == St::kLimp); CHECK(m.update(s, 3.5) == St::kLimp);
    m.onButton(B::kStand, E::kPressUp, 3.6); CHECK(m.update(s, 10) == St::kLimp); }
  { auto m = make(); m.update(ok(), 0); Sensors s = ok(); s.roll = -60 * D; hold(m, B::kStand, 1); CHECK(m.update(s, 3.01) == St::kLimp); }   // 옆으로 누움
  { auto m = make(); m.update(ok(), 0); Sensors s = ok(); s.pitch = 44 * D; hold(m, B::kStand, 1); CHECK(m.update(s, 3.01) == St::kPrepare); }   // 45° 안쪽이면 지금처럼 듣는다
  { auto m = rising(); fail(m, 13); m.update(allowed(), 15.1); fail(m, 18); m.update(allowed(), 20.1); fail(m, 23);   // 세 번 실패해 힘 없음이 된 뒤에도 같다
    CHECK(m.update(allowed(), 25.1) == St::kLimp); hold(m, B::kStand, 26); CHECK(m.update(allowed(), 28.01) == St::kLimp); CHECK(m.update(allowed(), 40) == St::kLimp); }
}
