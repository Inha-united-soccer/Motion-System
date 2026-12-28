#include "motion/prepare.h"

#include <algorithm>
#include <cmath>

namespace {
constexpr float kToRad = static_cast<float>(M_PI) / 180.f;
constexpr float kFullTilt = 15 * kToRad, kWeakTilt = 60 * kToRad;  // 이 사이에서 힘을 줄인다
constexpr float kWeakStiffness = 0.25f;
}  // namespace

float prepareStiffness(float tilt) {
  const float beyond = std::clamp((std::fabs(tilt) - kFullTilt) / (kWeakTilt - kFullTilt), 0.f, 1.f);
  return 1.f - beyond * (1.f - kWeakStiffness);
}

void PrepareMotion::start(const JointArray& measured, const JointCommand& pose, double now, double duration_s) {
  from_ = measured;
  pose_ = pose;
  started_ = now;
  duration_s_ = duration_s;
}

JointCommand PrepareMotion::command(double now, float tilt) const {
  // 0이면 시작 각도, 1이면 목표 자세.
  const float progress = static_cast<float>(std::clamp((now - started_) / duration_s_, 0.0, 1.0));
  const float stiffness = prepareStiffness(tilt);
  JointCommand command = pose_;
  for (std::size_t i = 0; i < kJointCount; ++i) {
    if (progress < 1.f) command.q[i] = from_[i] + progress * (pose_.q[i] - from_[i]);
    command.kp[i] *= stiffness;
    command.kd[i] *= stiffness;
  }
  return command;
}
