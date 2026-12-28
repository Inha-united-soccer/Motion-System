#include "motion/commander.h"

#include <algorithm>
#include <cmath>

#include "motion/limp.h"
#include "motion/policy.h"

void Commander::enter(MotionState state, const JointArray& measured, double now) {
  state_ = state;
  if (state == MotionState::kPrepare && settings_) {
    prepare_.start(measured, settings_->pose, now, settings_->duration_s);
  } else if (state == MotionState::kPolicy) {
    policy_since_ = now;
    policy_from_ = measured;
    policy_target_ = Policy::startPose();  // 예전에 정책이 낸 목표는 잊는다
  } else if (state == MotionState::kFall) {
    fall_.start(measured, now);
  }
}

bool Commander::policyRunning(double now) const {
  return state_ == MotionState::kPolicy && now - policy_since_ >= policy_blend_s_;
}

JointCommand Commander::command(const JointArray& measured, float roll, float pitch, double now) {
  switch (state_) {
    case MotionState::kPrepare:
      if (!settings_) break;  // 자세 값이 없으면 힘을 주지 않는다
      return prepare_.command(now, std::max(std::fabs(roll), std::fabs(pitch)));
    case MotionState::kPolicy: {
      if (policyRunning(now)) return policy_target_;
      // 들어온 순간의 각도에서 정책의 기본 자세까지 고르게 옮긴다. kp와 kd는 정책의 값을 쓴다.
      // 준비 자세는 다리를 편 자세이고 정책은 무릎을 굽힌 자세에서 시작하기 때문이다.
      JointCommand command = Policy::startPose();
      const float s = static_cast<float>(std::clamp((now - policy_since_) / policy_blend_s_, 0.0, 1.0));
      for (std::size_t i = 0; i < kJointCount; ++i) command.q[i] = policy_from_[i] + (command.q[i] - policy_from_[i]) * s;
      return command;
    }
    case MotionState::kFall:
      return fall_.command(measured, roll, pitch, now);
    case MotionState::kEmergency:
    case MotionState::kLimp:
      break;
  }
  return limpCommand(measured);
}
