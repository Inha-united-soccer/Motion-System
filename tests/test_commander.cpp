#include <algorithm>
#include <cmath>
#include "motion/commander.h"
#include "motion/policy.h"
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
    c.enter(St::kPrepare, a, 0); CHECK(limp(c.command(a, 0, 0, 1))); }
  { Commander c; c.setPrepare(settings); CHECK(c.prepareReady());
    c.enter(St::kLimp, a, 0);
    CHECK(limp(c.command(b, 0, 0, 1)) && c.command(b, 0, 0, 1).q == b && c.command(b, 0, 0, 1).kd[13] == 1.0f);  // 힘 없음은 지금 각도를 따라간다
    c.enter(St::kPrepare, a, 10);
    CHECK(c.command(b, 0, 0, 10).q == a && c.command(b, 0, 0, 10).kp[13] == 80);    // 들어온 순간의 각도에서 시작한다
    CHECK(c.command(b, 0, 0, 12).q[13] == 0.f);
    CHECK(c.command(b, 0, 1.5f, 12).kp[13] == 20);                               // 많이 기울면 힘을 25%로 줄인다
    c.enter(St::kEmergency, b, 13); CHECK(limp(c.command(b, 0, 0, 13)));            // 비상이면 바로 힘을 뺀다
    c.enter(St::kLimp, b, 14); CHECK(limp(c.command(b, 0, 0, 14)));
    c.enter(St::kPrepare, b, 20); CHECK(c.command(a, 0, 0, 20).q == b); }           // 다시 들어가면 그때의 각도에서 새로 시작한다
  { Commander c; c.setPrepare(settings); c.enter(St::kPrepare, a, 0); c.setPrepare(std::nullopt);
    c.enter(St::kPrepare, a, 5); CHECK(limp(c.command(a, 0, 0, 5))); }              // 값을 못 읽게 되면 힘을 주지 않는다

  // 정책 실행: 먼저 정책의 기본 자세로 옮기고, 그 뒤에는 정책이 낸 목표를 다음 목표가 올 때까지 유지한다
  { Commander c; c.setPolicyBlend(1.0); const JointCommand pose = Policy::startPose();
    c.enter(St::kPolicy, a, 10); CHECK(!c.policyRunning(10.5));
    CHECK(c.command(b, 0, 0, 10).q == a && c.command(b, 0, 0, 10).kp == pose.kp);                 // 들어온 순간의 각도에서, 정책의 kp로
    CHECK(std::fabs(c.command(b, 0, 0, 10.5).q[13] - (1.0f + pose.q[13]) / 2) < 1e-4f);           // 절반 왔다
    CHECK(c.policyRunning(11.0) && std::fabs(c.command(b, 0, 0, 11.0).q[13] - pose.q[13]) < 1e-5f && c.command(b, 0, 0, 30).q[10] == c.command(b, 0, 0, 11.0).q[10]);  // 다 오면 기본 자세를 유지한다
    JointCommand target = pose; target.q[13] = 0.9f; c.setPolicyTarget(target);
    CHECK(c.command(b, 0, 0, 11.02).q[13] == 0.9f && c.command(b, 0, 0, 11.03).q[13] == 0.9f);    // 정책의 목표를 다음 목표가 올 때까지 유지한다
    c.enter(St::kFall, b, 12); JointCommand f = c.command(b, 0, 1.2f, 12.002);
    CHECK(f.kp[13] == 0 && f.q[13] == b[13] && f.kp[1] > 0);                                      // 넘어짐: 팔·다리는 힘 없음, 머리만 힘
    CHECK(!c.policyRunning(12.5));
    c.enter(St::kPolicy, b, 20); CHECK(c.command(a, 0, 0, 20).q == b && !c.policyRunning(20.5));   // 다시 들어오면 새로 옮기고
    CHECK(std::fabs(c.command(a, 0, 0, 21.5).q[13] - pose.q[13]) < 1e-5f); }                      // 예전 목표(0.9)는 잊는다
  { Commander c; CHECK(!c.policyRunning(0)); c.enter(St::kLimp, a, 0); CHECK(!c.policyRunning(5)); }   // 정책 실행 상태가 아니면 정책을 돌리지 않는다
}
