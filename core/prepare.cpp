#include "core/prepare.h"

// 이름과 범위: booster_deploy/tasks/walk_kick_all.py의 K1_22DOF_JOINT_POS_LIMITS
// limp_kd: B-Human Config/Robots/Default/K1/motorParameters.cfg의 dDamping
const std::array<JointInfo, kJointCount> kJoints{{
    {"Head_Yaw", -1.0f, 1.0f, 0.0f},
    {"Head_Pitch", -0.349f, 0.855f, 0.0f},
    {"Left_Shoulder_Pitch", -3.316f, 1.22f, 0.5f},
    {"Left_Shoulder_Roll", -1.74f, 1.57f, 0.5f},
    {"Left_Elbow_Pitch", -2.27f, 2.27f, 0.5f},
    {"Left_Elbow_Yaw", -2.44f, 0.0f, 0.5f},
    {"Right_Shoulder_Pitch", -3.316f, 1.22f, 0.5f},
    {"Right_Shoulder_Roll", -1.57f, 1.74f, 0.5f},
    {"Right_Elbow_Pitch", -2.27f, 2.27f, 0.5f},
    {"Right_Elbow_Yaw", 0.0f, 2.44f, 0.5f},
    {"Left_Hip_Pitch", -3.0f, 2.21f, 1.0f},
    {"Left_Hip_Roll", -0.4f, 1.57f, 1.0f},
    {"Left_Hip_Yaw", -1.0f, 1.0f, 1.0f},
    {"Left_Knee_Pitch", 0.0f, 2.23f, 1.0f},
    {"Left_Ankle_Pitch", -0.87f, 0.345f, 1.0f},
    {"Left_Ankle_Roll", -0.345f, 0.345f, 1.0f},
    {"Right_Hip_Pitch", -3.0f, 2.21f, 1.0f},
    {"Right_Hip_Roll", -1.57f, 0.4f, 1.0f},
    {"Right_Hip_Yaw", -1.0f, 1.0f, 1.0f},
    {"Right_Knee_Pitch", 0.0f, 2.23f, 1.0f},
    {"Right_Ankle_Pitch", -0.87f, 0.345f, 1.0f},
    {"Right_Ankle_Roll", -0.345f, 0.345f, 1.0f},
}};

JointCommand limpCommand(const JointArray& measured) {
  JointCommand command;
  command.q = measured;
  for (std::size_t i = 0; i < kJointCount; ++i) command.kd[i] = kJoints[i].limp_kd;
  return command;
}
