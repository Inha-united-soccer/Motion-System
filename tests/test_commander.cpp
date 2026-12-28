#include <algorithm>
#include "motion/commander.h"
#include "check.h"
using St = MotionState;
static bool limp(const JointCommand& c) { return std::all_of(c.kp.begin(), c.kp.end(), [](float k) { return k == 0.f; }); }
int main() {
  PrepareSettings settings;
  settings.pose.kp.fill(80.f); settings.pose.kd.fill(4.f);
  settings.duration_s = 2.0;
  JointArray a{}; a[13] = 1.0f;
  JointArray b{}; b[13] = 0.7f;

  { Commander c; CHECK(!c.prepareReady());                                    // 자세 값이 없으면 준비 자세로 가지 않는다
    c.enter(St::kPrepare, a, 0); CHECK(limp(c.command(a, 0, 1))); }
  { Commander c; c.setPrepare(settings); CHECK(c.prepareReady());
    c.enter(St::kLimp, a, 0);
    CHECK(limp(c.command(b, 0, 1)) && c.command(b, 0, 1).q == b && c.command(b, 0, 1).kd[13] == 1.0f);  // 힘 없음은 지금 각도를 따라간다
    c.enter(St::kPrepare, a, 10);
    CHECK(c.command(b, 0, 10).q == a && c.command(b, 0, 10).kp[13] == 80);    // 들어온 순간의 각도에서 시작한다
    CHECK(c.command(b, 0, 12).q[13] == 0.f);
    CHECK(c.command(b, 1.5f, 12).kp[13] == 20);                               // 많이 기울면 힘을 25%로 줄인다
    c.enter(St::kEmergency, b, 13); CHECK(limp(c.command(b, 0, 13)));            // 비상이면 바로 힘을 뺀다
    c.enter(St::kLimp, b, 14); CHECK(limp(c.command(b, 0, 14)));
    c.enter(St::kPrepare, b, 20); CHECK(c.command(a, 0, 20).q == b); }           // 다시 들어가면 그때의 각도에서 새로 시작한다
  { Commander c; c.setPrepare(settings); c.enter(St::kPrepare, a, 0); c.setPrepare(std::nullopt);
    c.enter(St::kPrepare, a, 5); CHECK(limp(c.command(a, 0, 5))); }              // 값을 못 읽게 되면 힘을 주지 않는다
}
