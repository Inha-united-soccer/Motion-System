#include "guard/guard_logic.h"
#include "check.h"
using S = GuardLogic::State; using E = ButtonEvent; using M = RobotMode;
static GuardLogic running() {
  GuardLogic g;
  g.onMode(M::kDamping, 0); g.onF1(E::kPressDown, 1); g.onF1(E::kLongPressStart, 2);
  g.onMode(M::kCustom, 2.1); g.onF1(E::kPressUp, 2.5);
  return g;
}
int main() {
  { GuardLogic g; g.onMode(M::kWalking, 0); CHECK(g.request() == M::kUnknown); }  // 걷는 로봇을 켜자마자 넘어뜨리지 않는다
  { GuardLogic g; g.onMode(M::kCustom, 0); CHECK(g.request() == M::kDamping); }   // 죽었다가 다시 켜진 경우
  { GuardLogic g; g.onMode(M::kDamping, 0); g.onF1(E::kPressDown, 1);             // 이미 비상이면 길게 한 번만
    CHECK(g.request() == M::kUnknown); g.onF1(E::kLongPressStart, 2); CHECK(g.request() == M::kCustom); }
  { auto g = running(); CHECK(g.state() == S::kRunning && g.request() == M::kUnknown); }
  { auto g = running(); g.onF1(E::kPressDown, 5); CHECK(g.request() == M::kDamping);
    g.onMode(M::kCustom, 5.1); CHECK(g.request() == M::kDamping);                 // DAMP가 될 때까지 계속 요청
    g.onMode(M::kDamping, 5.2); g.onF1(E::kLongPressStart, 6);
    CHECK(g.request() == M::kUnknown);                                            // 누른 채로는 다시 켜지지 않는다
    g.onF1(E::kPressUp, 7); g.onF1(E::kPressDown, 8); g.onF1(E::kLongPressStart, 9); CHECK(g.request() == M::kCustom); }
  { auto g = running(); g.onMode(M::kDamping, 5); CHECK(g.state() == S::kEmergency);  // 리모컨 LT+BACK으로 DAMP
    g.onF1(E::kPressDown, 6); g.onF1(E::kLongPressStart, 7); CHECK(g.request() == M::kCustom); }
  { auto g = running(); g.onMode(M::kPrepare, 5); g.onF1(E::kPressDown, 6); CHECK(g.request() == M::kDamping); }
  { GuardLogic g; g.onMode(M::kDamping, 0); g.onF1(E::kPressDown, 1); g.onF1(E::kLongPressStart, 2);
    g.onMode(M::kDamping, 5.5); CHECK(g.state() == S::kEmergency && g.request() == M::kDamping); }  // 3초 안에 안 되면 포기
  { auto g = running(); g.onF1(E::kPressDown, 5); g.onMode(M::kDamping, 5.1);     // "뗐다"는 신호를 놓친 경우
    g.onF1(E::kPressDown, 8); g.onF1(E::kLongPressStart, 9); CHECK(g.request() == M::kCustom); }
  { GuardLogic g; g.onMode(M::kDamping, 0); g.onF1(E::kPressDown, 1); g.onF1(E::kLongPressStart, 2);  // 들어가는 도중에 비상
    g.onF1(E::kPressUp, 2.1); g.onF1(E::kPressDown, 2.2); g.onMode(M::kDamping, 2.3);
    g.onMode(M::kCustom, 2.4); CHECK(g.request() == M::kDamping); }               // 늦게 CUSTOM이 되어도 DAMP로 되돌린다
  { GuardLogic g; g.onMode(M::kDamping, 0); g.onF1(E::kPressDown, 1); g.onF1(E::kLongPressStart, 2);
    g.onMode(M::kDamping, 5.5); g.onMode(M::kDamping, 5.6); g.onMode(M::kCustom, 5.7); CHECK(g.request() == M::kDamping); }
}
