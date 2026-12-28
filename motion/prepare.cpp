#include "motion/prepare.h"

#include <algorithm>

void PrepareMotion::start(const JointArray& measured, const JointCommand& pose, double now, double duration_s,
                          float gain_scale) {
  from_ = measured;
  pose_ = pose;
  for (float& kp : pose_.kp) kp *= gain_scale;
  started_ = now;
  duration_s_ = duration_s;
}

JointCommand PrepareMotion::command(double now) const {
  // 0이면 시작 각도, 1이면 목표 자세.
  const float progress = static_cast<float>(std::clamp((now - started_) / duration_s_, 0.0, 1.0));
  JointCommand command = pose_;
  if (progress < 1.f) {
    for (std::size_t i = 0; i < kJointCount; ++i) command.q[i] = from_[i] + progress * (pose_.q[i] - from_[i]);
  }
  return command;
}
