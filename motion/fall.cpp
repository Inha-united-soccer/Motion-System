#include "motion/fall.h"

#include <algorithm>
#include <cmath>

#include "motion/limp.h"

namespace {

// 값의 근거: B-Human Config/Robots/Default/K1/restrictiveFallEngine.cfg, RestrictiveFallEngine.cpp
constexpr float kToRad = static_cast<float>(M_PI) / 180.f;
constexpr float kTiltStart = 15 * kToRad, kTiltFull = 60 * kToRad;  // 이 사이에서 머리 각도와 힘이 바뀐다 (stiffnessTorsoRange)
constexpr float kHeadAngle = 20 * kToRad;                           // 가장 많이 드는 각도 (headFallAngle)
constexpr float kHeadBackLimit = -17 * kToRad;                      // 뒤로 젖히는 한계 (K1 headLimits. 관절 한계는 -20°)
constexpr float kHeadSpeed = 60 * kToRad;                           // 머리가 움직이는 가장 빠른 속도 /s (jointSpeed)
constexpr float kMaxDifference = 2 * kToRad;                        // 목표는 측정 각도에서 이 안에 둔다 (maxPositionDifference)
constexpr float kMinForce = 0.25f;                                  // 많이 기울었을 때 남기는 힘의 비율 (stiffnessRange 25~100)
constexpr float kHeadKp = 10.f, kHeadKd = 1.2f;                     // 머리의 kp, kd (K1 motorParameters의 머리 값)
constexpr double kLongestStep = 0.02;                               // 명령이 늦게 불려도 이만큼 지난 것으로만 본다
constexpr int kHeadYaw = 0, kHeadPitch = 1;

}  // namespace

bool FallDetector::update(float roll, float pitch, double now) {
  const float tilt = std::max(std::fabs(roll), std::fabs(pitch));
  if (!(tilt > angle_)) {  // 숫자가 아닌 값도 여기로 온다
    over_ = false;
    return false;
  }
  if (!over_) {
    over_ = true;
    over_since_ = now;
  }
  return now - over_since_ >= confirm_s_;
}

void FallDetector::reset() { over_ = false; }

void FallMotion::start(const JointArray& measured, double now) {
  head_yaw_ = measured[kHeadYaw];
  head_pitch_ = measured[kHeadPitch];
  last_ = now;
}

JointCommand FallMotion::command(const JointArray& measured, float roll, float pitch, double now) {
  JointCommand command = limpCommand(measured);  // 팔·다리는 힘 없음. 아래에서 머리 2개만 바꾼다

  // 얼마나 기울었는지: 15°에서 0, 60°부터 1
  const float tilt = std::max(std::fabs(roll), std::fabs(pitch));
  const float ratio = std::clamp((tilt - kTiltStart) / (kTiltFull - kTiltStart), 0.f, 1.f);

  // 머리 목표: 앞으로 넘어지면(pitch > 0) 뒤로 젖히고(-), 뒤로 넘어지면 숙인다(+). 좌우는 가운데로.
  const float pitch_target = std::clamp((pitch > 0 ? -1.f : 1.f) * kHeadAngle * ratio, kHeadBackLimit, kHeadAngle);
  const float max_move = kHeadSpeed * static_cast<float>(std::clamp(now - last_, 0.0, kLongestStep));
  last_ = now;
  const auto approach = [max_move](float sent, float target, float measured_angle) {
    const float reachable = std::clamp(target, measured_angle - kMaxDifference, measured_angle + kMaxDifference);
    return sent + std::clamp(reachable - sent, -max_move, max_move);
  };
  head_yaw_ = approach(head_yaw_, 0.f, measured[kHeadYaw]);
  head_pitch_ = approach(head_pitch_, pitch_target, measured[kHeadPitch]);

  const float force = 1.f - (1.f - kMinForce) * ratio;  // 15°에서 100%, 60°부터 25%
  for (int joint : {kHeadYaw, kHeadPitch}) {
    command.kp[joint] = kHeadKp * force;
    command.kd[joint] = kHeadKd * force;
  }
  command.q[kHeadYaw] = head_yaw_;
  command.q[kHeadPitch] = head_pitch_;
  return command;
}
