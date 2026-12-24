#pragma once
#include "core/types.h"

struct JointInfo {
  const char* name;
  float min, max;  // 움직일 수 있는 범위 (rad)
  float limp_kd;   // 힘 없음 상태의 감쇠
};
extern const std::array<JointInfo, kJointCount> kJoints;  // SDK 순서

// 힘 없음: kp=0이라 자세를 잡지 않고, 감쇠만 걸어 손으로 움직이면 부드럽게 따라온다.
JointCommand limpCommand(const JointArray& measured);
