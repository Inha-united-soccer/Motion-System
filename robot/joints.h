#pragma once
#include "common/types.h"

// K1 관절 22개의 이름과 움직일 수 있는 범위. 순서는 Booster SDK와 같다.
struct JointInfo {
  const char* name;
  float min, max;  // 움직일 수 있는 범위 (rad)
  float limp_kd;   // 힘 없음 상태의 감쇠
};
extern const std::array<JointInfo, kJointCount> kJoints;
