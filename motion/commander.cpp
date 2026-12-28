#include "motion/commander.h"

#include "motion/limp.h"

void Commander::enter(MotionState state, const JointArray& measured, double now) {
  preparing_ = state == MotionState::kPrepare && settings_.has_value();
  if (preparing_) prepare_.start(measured, settings_->pose, now, settings_->duration_s, settings_->gain_scale);
}

JointCommand Commander::command(const JointArray& measured, double now) const {
  return preparing_ ? prepare_.command(now) : limpCommand(measured);
}
