#include <cstring>
#include "motion/limp.h"
#include "robot/joints.h"
#include "check.h"
int main() {
  CHECK(kJoints[13].name && !std::strcmp(kJoints[13].name, "Left_Knee_Pitch") && kJoints[13].min == 0.f);  // SDK 순서
  CHECK(!std::strcmp(kJoints[21].name, "Right_Ankle_Roll"));

  JointArray now{};
  now[13] = 1.0f;
  auto l = limpCommand(now);
  CHECK(l.q[13] == 1.0f && l.kp[13] == 0 && l.kd[13] == 1.0f && l.kd[0] == 0 && l.kd[2] == 0.5f);
}
