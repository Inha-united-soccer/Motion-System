#pragma once
#include "common/types.h"

// 준비 자세로 가는 움직임. 시작한 순간의 각도에서 목표 자세까지 정해진 시간 동안 고르게 옮기고, 그 뒤에는 유지한다.
class PrepareMotion {
 public:
  // measured: 지금 관절 각도. pose: 목표 각도와 kp, kd. kp에만 gain_scale을 곱한다.
  void start(const JointArray& measured, const JointCommand& pose, double now, double duration_s, float gain_scale);
  JointCommand command(double now) const;

 private:
  JointArray from_{};
  JointCommand pose_;
  double started_ = 0, duration_s_ = 1;
};
