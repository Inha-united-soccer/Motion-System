#pragma once
#include "common/types.h"

// 몸통이 기울어진 정도(rad)에 따라 준비 자세의 힘에 곱할 값. B-Human과 같다.
// 15도까지는 1(전체 힘), 60도부터는 0.25, 그 사이는 고르게 줄어든다.
// 넘어지고 있거나 누워 있는 로봇이 센 힘으로 버티지 않게 한다.
float prepareStiffness(float tilt);

// 준비 자세로 가는 움직임. 시작한 순간의 각도에서 목표 자세까지 정해진 시간 동안 고르게 옮기고, 그 뒤에는 유지한다.
class PrepareMotion {
 public:
  // measured: 지금 관절 각도. pose: 목표 각도와 kp, kd.
  void start(const JointArray& measured, const JointCommand& pose, double now, double duration_s);
  // tilt: 몸통이 기울어진 정도(rad). kp와 kd에 prepareStiffness(tilt)를 곱한다.
  JointCommand command(double now, float tilt) const;

 private:
  JointArray from_{};
  JointCommand pose_;
  double started_ = 0, duration_s_ = 1;
};
