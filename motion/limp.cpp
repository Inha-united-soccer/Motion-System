#include "motion/limp.h"

#include "robot/joints.h"

JointCommand limpCommand(const JointArray& measured) {
  JointCommand command;
  command.q = measured;
  for (std::size_t i = 0; i < kJointCount; ++i) command.kd[i] = kJoints[i].limp_kd;
  return command;
}
