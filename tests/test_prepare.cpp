#include <cmath>
#include "motion/prepare.h"
#include "check.h"
static const float D = float(M_PI) / 180.f;
int main() {
  JointCommand pose;
  pose.q.fill(0.f); pose.kp.fill(80.f); pose.kd.fill(4.f);
  pose.q[3] = -1.4f;
  JointArray measured{};
  measured[13] = 1.0f; measured[3] = 0.6f;

  PrepareMotion m;
  m.start(measured, pose, 10.0, 2.0);
  CHECK(m.command(10.0, 0).q == measured);                                                // 시작할 때 튀지 않는다
  CHECK(std::fabs(m.command(11.0, 0).q[13] - 0.5f) < 1e-5f && std::fabs(m.command(11.0, 0).q[3] + 0.4f) < 1e-5f);
  CHECK(m.command(12.0, 0).q == pose.q && m.command(99.0, 0).q == pose.q);                // 도착한 뒤에는 그대로 유지
  CHECK(m.command(9.0, 0).q == measured);                                                 // 시작 전 시각이 와도 넘어가지 않는다
  CHECK(m.command(10.0, 0).kp[13] == 80 && m.command(10.0, 0).kd[13] == 4);               // 똑바로 서 있으면 파일 값 그대로

  // 몸통이 기울면 힘을 줄인다 (B-Human과 같다): 15도까지 100%, 60도부터 25%, 그 사이는 고르게.
  CHECK(prepareStiffness(0) == 1.f && prepareStiffness(15 * D) == 1.f && prepareStiffness(-10 * D) == 1.f);
  CHECK(std::fabs(prepareStiffness(37.5f * D) - 0.625f) < 1e-5f && std::fabs(prepareStiffness(-37.5f * D) - 0.625f) < 1e-5f);
  CHECK(prepareStiffness(60 * D) == 0.25f && prepareStiffness(170 * D) == 0.25f);
  const JointCommand tilted = m.command(12.0, 60 * D);
  CHECK(tilted.kp[13] == 20 && tilted.kd[13] == 1 && tilted.q == pose.q);                 // kp와 kd를 같이 줄이고, 목표 각도는 그대로
}
