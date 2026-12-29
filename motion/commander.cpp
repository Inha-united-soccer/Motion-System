#include "motion/commander.h"

#include <algorithm>
#include <cmath>

#include "motion/limp.h"
#include "motion/policy.h"

void Commander::enter(MotionState state, const JointArray& measured, double now) {
  const bool from_policy = state_ == MotionState::kPolicy && sent_valid_;
  const bool from_getup = state_ == MotionState::kGetUp;
  state_ = state;
  sent_valid_ = false;
  if (state == MotionState::kPrepare && settings_) {
    // 정책 실행 중에 STAND를 누른 경우: 마지막으로 보낸 목표에서 출발한다.
    // 측정한 각도에서 출발하면 그 순간 목표와 각도가 같아져 힘이 0이 되고, 몸무게를 받치던 다리가 꺼진다.
    prepare_.start(from_policy ? sent_.q : measured, settings_->pose, now, settings_->duration_s);
  } else if (state == MotionState::kPolicy) {
    policy_since_ = now;
    policy_from_ = measured;
    policy_target_ = Policy::startPose();  // 예전에 정책이 낸 목표는 잊는다
    if (from_getup) {
      // 일어난 직후에는 기본 자세로 옮기지 않고 바로 정책에 맡긴다. 위치 제어만으로 자세를 옮기면 넘어진다
      // (시뮬레이션에서 절반이 넘어졌다). 정책의 첫 목표가 오기 전까지는 지금 각도를 정책의 kp, kd로 붙잡는다.
      policy_since_ = now - policy_blend_s_;
      policy_target_.q = measured;
    }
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
      sent_ = policy_target_;
      if (!policyRunning(now)) {
        // 들어온 순간의 각도에서 정책의 기본 자세까지 고르게 옮긴다. kp와 kd는 정책의 값을 쓴다.
        // 준비 자세는 다리를 편 자세이고 정책은 무릎을 굽힌 자세에서 시작하기 때문이다.
        sent_ = Policy::startPose();
        const float s = static_cast<float>(std::clamp((now - policy_since_) / policy_blend_s_, 0.0, 1.0));
        for (std::size_t i = 0; i < kJointCount; ++i) sent_.q[i] = policy_from_[i] + (sent_.q[i] - policy_from_[i]) * s;
      }
      sent_valid_ = true;
      return sent_;
    }
    case MotionState::kFall:
      return fall_.command(measured, roll, pitch, now);
    case MotionState::kGetUp:
      if (getup_) return getup_->command(measured);
      break;
    case MotionState::kEmergency:
    case MotionState::kLimp:
    case MotionState::kFallen:
      break;
  }
  return limpCommand(measured);
}
