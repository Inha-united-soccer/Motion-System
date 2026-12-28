#include <cmath>
#include "motion/prepare.h"
#include "check.h"
int main() {
  JointCommand pose;
  pose.q.fill(0.f); pose.kp.fill(80.f); pose.kd.fill(4.f);
  pose.q[3] = -1.4f;
  JointArray measured{};
  measured[13] = 1.0f; measured[3] = 0.6f;

  PrepareMotion m;
  m.start(measured, pose, 10.0, 2.0, 0.5f);
  CHECK(m.command(10.0).q == measured);                                                   // 시작할 때 튀지 않는다
  CHECK(std::fabs(m.command(11.0).q[13] - 0.5f) < 1e-5f && std::fabs(m.command(11.0).q[3] + 0.4f) < 1e-5f);
  CHECK(m.command(12.0).q == pose.q && m.command(99.0).q == pose.q);                      // 도착한 뒤에는 그대로 유지
  CHECK(m.command(9.0).q == measured);                                                    // 시작 전 시각이 와도 넘어가지 않는다
  CHECK(m.command(10.0).kp[13] == 40 && m.command(10.0).kd[13] == 4);                     // kp에만 곱한다
  CHECK(m.command(12.0).kp[13] == 40);
}
