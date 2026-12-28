#include <cmath>
#include "motion/fall.h"
#include "robot/joints.h"
#include "check.h"
static const float D = float(M_PI) / 180.f;
static bool near(float a, float b) { return std::fabs(a - b) < 1e-3f; }
// 머리가 명령을 그대로 따라온다고 보고 seconds 동안 돌린 뒤의 마지막 명령
static JointCommand run(FallMotion& m, JointArray& q, float roll, float pitch, double seconds) {
  JointCommand c;
  for (int k = 1; k <= seconds / 0.002; ++k) { c = m.command(q, roll, pitch, 0.002 * k); q[0] = c.q[0]; q[1] = c.q[1]; }
  return c;
}
int main() {
  { FallDetector d(45 * D, 0.02); CHECK(!d.update(0, 44 * D, 0)); CHECK(!d.update(0, 46 * D, 1.00));
    CHECK(!d.update(0, 46 * D, 1.01)); CHECK(d.update(0, 46 * D, 1.02)); }                       // 20 ms 동안 계속 넘어야 한다
  { FallDetector d(45 * D, 0.02); d.update(-50 * D, 0, 1.00); d.update(0, 0, 1.01);
    CHECK(!d.update(-50 * D, 0, 1.02)); CHECK(d.update(-50 * D, 0, 1.04)); }                     // 한 번 튄 값은 무시한다. 좌우도 본다
  { FallDetector d(45 * D, 0.02); CHECK(!d.update(NAN, 0, 1) && !d.update(NAN, 0, 2)); }
  { FallDetector d(45 * D, 0); CHECK(d.update(0, -46 * D, 1)); }                                 // 0이면 바로
  { FallDetector d(45 * D, 0.02); d.update(0, 50 * D, 1.00); d.reset(); CHECK(!d.update(0, 50 * D, 1.03)); }   // reset 뒤에는 처음부터 다시 잰다
  // 앞으로 넘어짐: 팔·다리는 힘 없음, 머리는 뒤로
  { FallMotion m; JointArray q{}; q[5] = 0.3f; q[0] = 0.5f; m.start(q, 0);
    JointCommand c = m.command(q, 0, 70 * D, 0.002);
    for (std::size_t i = 2; i < kJointCount; ++i) CHECK(c.kp[i] == 0 && c.q[i] == q[i] && c.kd[i] == kJoints[i].limp_kd);
    CHECK(c.q[1] < 0 && c.q[1] > -0.13f * D && c.q[0] < 0.5f);                                    // 60°/s 이하로 움직인다
    CHECK(near(c.kp[1], 2.5f) && near(c.kd[1], 0.3f) && near(c.kp[0], 2.5f));                    // 60° 넘게 기울면 힘 25%
    c = run(m, q, 0, 70 * D, 2.0); CHECK(near(c.q[1], -17 * D) && near(c.q[0], 0)); }            // 뒤로는 17°까지, yaw는 가운데로
  { FallMotion m; JointArray q{}; m.start(q, 0); CHECK(near(run(m, q, 0, -70 * D, 2.0).q[1], 20 * D)); }   // 뒤로 넘어지면 숙인다
  { FallMotion m; JointArray q{}; m.start(q, 0); JointCommand c = run(m, q, 37.5f * D, 10 * D, 2.0);
    CHECK(near(c.q[1], -10 * D) && near(c.kp[1], 6.25f)); }                                      // 좌우로 37.5°: 절반
  { FallMotion m; JointArray q{}; m.start(q, 0); JointCommand c = run(m, q, 0, 10 * D, 2.0); CHECK(near(c.q[1], 0) && near(c.kp[1], 10)); }
  // 머리가 따라오지 않으면 측정 각도에서 2° 안에 머문다
  { FallMotion m; JointArray q{}; m.start(q, 0); JointCommand c; for (int k = 1; k <= 1000; ++k) c = m.command(q, 0, 70 * D, 0.002 * k);
    CHECK(near(c.q[1], -2 * D)); }
  // 명령이 오랜만에 불려도 머리가 한 번에 멀리 가지 않는다 (20 ms어치까지만)
  { FallMotion m; JointArray q{}; q[1] = 0.5f; m.start(q, 0); JointCommand c = m.command(q, 0, 70 * D, 5.0);
    CHECK(c.q[1] < 0.5f && c.q[1] > 0.5f - 1.21f * D); }
}
