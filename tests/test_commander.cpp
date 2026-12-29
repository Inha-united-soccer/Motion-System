#include <algorithm>
#include <cmath>
#include "motion/commander.h"
#include "motion/getup.h"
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

  // 검토 I2: 정책 실행 중 STAND → 준비 자세는 "마지막으로 보낸 목표"에서 출발한다.
  // 측정한 각도에서 출발하면 그 순간 힘이 0이 되어, 몸무게를 받치던 다리가 꺼진다.
  { Commander c; c.setPrepare(settings); c.setPolicyBlend(1.0); JointCommand target = Policy::startPose(); target.q[13] = 0.9f;
    c.enter(St::kPolicy, a, 10); c.command(a, 0, 0, 11.0); c.setPolicyTarget(target); c.command(b, 0, 0, 11.02);
    c.enter(St::kPrepare, b, 12); CHECK(c.command(b, 0, 0, 12).q[13] == 0.9f);                     // 측정값 0.7이 아니라 보내던 0.9에서
    CHECK(std::fabs(c.command(b, 0, 0, 13).q[13] - 0.45f) < 1e-4f && c.command(b, 0, 0, 14).q[13] == 0.f); }
  { Commander c; c.setPrepare(settings); c.setPolicyBlend(1.0);                                    // 기본 자세로 옮기는 도중에 STAND
    c.enter(St::kPolicy, a, 10); const float sent = c.command(b, 0, 0, 10.5).q[13];
    c.enter(St::kPrepare, b, 10.6); CHECK(c.command(b, 0, 0, 10.6).q[13] == sent); }
  { Commander c; c.setPrepare(settings); c.enter(St::kLimp, a, 0); c.command(b, 0, 0, 1);            // 힘 없음에서는 지금처럼 측정한 각도에서
    c.enter(St::kPrepare, a, 2); CHECK(c.command(b, 0, 0, 2).q == a); }
  // ---- 넘어진 뒤 일어나기 ----
  // 넘어져 누움: 힘 없음과 같다
  { Commander c; c.enter(St::kFallen, a, 0); CHECK(limp(c.command(a, 0, 0, 1))); }
  // 일어나기: GetUp이 내는 명령을 그대로 보낸다. GetUp을 정해 주지 않았으면 힘 없음이다
  { GetUp g([](const float*, float* out) { std::fill(out, out + 22, 0.5f); return true; });
    g.start(); GetUpInputs in; in.q = a; CHECK(g.step(in));
    Commander c; c.setGetUp(&g); c.enter(St::kGetUp, a, 0);
    const JointCommand got = c.command(b, 0, 0, 0.5), want = g.command(b);
    for (std::size_t i = 0; i < kJointCount; ++i) CHECK(got.q[i] == want.q[i] && got.kp[i] == want.kp[i] && got.kd[i] == want.kd[i]);
    CHECK(!limp(got) && got.kp[13] == 40);
    Commander none; none.enter(St::kGetUp, a, 0); CHECK(limp(none.command(a, 0, 0, 1))); }
  // 일어나기 → 정책 실행: 기준 자세로 옮기기를 건너뛰고 들어온 순간부터 정책을 돌린다
  { GetUp g([](const float*, float* out) { std::fill(out, out + 22, 0.f); return true; });
    Commander c; c.setPolicyBlend(1.0); c.setGetUp(&g); c.enter(St::kGetUp, a, 0); c.command(a, 0, 0, 1);
    c.enter(St::kPolicy, b, 5.0); CHECK(c.policyRunning(5.0));
    const JointCommand pose = Policy::startPose(), first = c.command(b, 0, 0, 5.0);
    for (std::size_t i = 0; i < kJointCount; ++i) CHECK(first.q[i] == b[i] && first.kp[i] == pose.kp[i] && first.kd[i] == pose.kd[i]);   // 첫 목표가 오기 전: 측정각을 정책의 kp, kd로
    JointArray moved = b; moved[13] = 0.2f; CHECK(c.command(moved, 0, 0, 5.002).q[13] == b[13]);       // 들어온 순간의 각도를 붙잡는다
    JointCommand target = pose; target.q[13] = 0.9f; c.setPolicyTarget(target);
    CHECK(c.command(b, 0, 0, 5.004).q[13] == 0.9f); }                                                 // 정책의 목표가 오면 바로 그 값
  // 준비 자세 → 정책 실행은 지금처럼 기준 자세로 옮긴 뒤에 정책을 돌린다
  { Commander c; c.setPrepare(settings); c.setPolicyBlend(1.0); c.enter(St::kPrepare, a, 0); c.command(a, 0, 0, 1);
    c.enter(St::kPolicy, a, 3.0); CHECK(!c.policyRunning(3.0) && !c.policyRunning(3.9) && c.policyRunning(4.0)); }
  // 일어나기에 실패해 넘어짐으로 갔다가 다음 시도에서 성공해도 바로 정책을 돌린다. 넘어짐에서 곧장 온 것은 아니다
  { GetUp g([](const float*, float* out) { std::fill(out, out + 22, 0.f); return true; });
    Commander c; c.setPolicyBlend(1.0); c.setGetUp(&g);
    c.enter(St::kGetUp, a, 0); c.enter(St::kFall, a, 3); c.enter(St::kFallen, a, 5); c.enter(St::kGetUp, a, 6); c.enter(St::kPolicy, a, 8);
    CHECK(c.policyRunning(8)); }
}
