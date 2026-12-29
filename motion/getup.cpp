#include "motion/getup.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "robot/joints.h"

namespace {

// ---------------------------------------------------------------------------------------------
// 정책에 묶인 값. 정책 파일을 바꾸면 여기를 같이 본다. 설정 파일에서 바꾸지 않는다.
// 22개짜리는 SDK 순서(머리 2, 왼팔 4, 오른팔 4, 왼다리 6, 오른다리 6)이다.
//   기준 자세: B-Human GetUpEngine.cpp의 offsetFast
//   kp, kd, 최대 토크: 정책 파일과 같은 폴더의 motorParameters_k1.cfg의 low
// ---------------------------------------------------------------------------------------------
const JointArray kOffset = {0.f, 0.f,
                            0.f,   -1.4f, -0.4f, 0.f,  0.f,   1.4f, 0.4f, 0.f,
                            -0.2f, 0.f,   0.f,   0.4f, -0.2f, 0.f,
                            -0.2f, 0.f,   0.f,   0.4f, -0.2f, 0.f};
const JointArray kKp = {10, 10, 20, 20, 20, 20, 20, 20, 20, 20,
                        40, 40, 40, 40, 30, 30, 40, 40, 40, 40, 30, 30};
const JointArray kKd = {1.2f, 1.2f, 1, 1, 1, 1, 1, 1, 1, 1,
                        4, 4, 4, 4, 2, 2, 4, 4, 4, 4, 2, 2};
const JointArray kMaxTorque = {7, 7, 14, 14, 14, 14, 14, 14, 14, 14,   // N·m
                               40, 40, 36, 56, 36, 36, 40, 40, 36, 56, 36, 36};
constexpr float kActionClip = 3.0f;  // 정책 출력을 ±3으로 자른다 (getUpEngine.cfg의 clipActions)
constexpr float kVelocityScale = 0.1f;
constexpr int kTraceSteps = 10;        // 기록은 정책 10번(0.2초)마다 한 줄
constexpr int kFirstLeg = 10;        // 다리 관절이 시작하는 번호

// 입력 72개에서 각 묶음이 시작하는 자리
enum { kGyro = 0, kGravity = 3, kJoint = 6, kVelocity = 28, kAction = 50 };

// seconds가 정책 몇 번에 해당하는지. 적어도 한 번이다.
int stepsFor(double seconds) { return std::max(1, static_cast<int>(std::lround(seconds / kGetUpDt))); }

template <typename Values>
bool allFinite(const Values& values) {
  return std::all_of(values.begin(), values.end(), [](float v) { return std::isfinite(v); });
}

}  // namespace

GetUp::GetUp(Model model, const GetUpSettings& settings) : model_(std::move(model)), settings_(settings) { start(); }

void GetUp::start() {
  last_action_.fill(0.f);
  has_target_ = false;
  done_ = failed_ = false;
  steps_ = good_steps_ = 0;
  trace_count_ = window_steps_ = 0;
  window_ = {};
  last_tilt_ = last_gyro_ = last_leg_ = 0.f;
}

bool GetUp::step(const GetUpInputs& in) {
  ++steps_;
  if (!allFinite(in.q) || !allFinite(in.dq) || !allFinite(in.gyro) || !std::isfinite(in.roll) || !std::isfinite(in.pitch)) {
    failed_ = true;
    return false;
  }

  // 1. 입력: 각속도 3, 중력 방향 3, 관절각 − 기준 22, 관절 속도 × 0.1 22, 앞 출력 22
  //    관절각은 움직일 수 있는 범위로 자른 값을 쓴다. 중력 방향의 식은 걷기 정책(motion/policy.cpp)과 같다.
  JointArray q;
  for (std::size_t i = 0; i < kJointCount; ++i) q[i] = std::clamp(in.q[i], kJoints[i].min, kJoints[i].max);
  const std::array<float, 3> gravity = {std::sin(in.pitch), -std::cos(in.pitch) * std::sin(in.roll),
                                        -std::cos(in.pitch) * std::cos(in.roll)};
  std::copy(in.gyro.begin(), in.gyro.end(), input_.begin() + kGyro);
  std::copy(gravity.begin(), gravity.end(), input_.begin() + kGravity);
  for (std::size_t i = 0; i < kJointCount; ++i) {
    input_[kJoint + i] = q[i] - kOffset[i];
    input_[kVelocity + i] = in.dq[i] * kVelocityScale;
    input_[kAction + i] = last_action_[i];
  }

  // 2. 정책
  if (!model_(input_.data(), output_.data()) || !allFinite(output_)) {
    failed_ = true;
    return false;
  }

  // 3. 목표 = 지금 관절각 + 출력. 기준 자세에 더하는 것이 아니다. 목표는 관절 범위로 자르지 않는다(B-Human과 같다).
  //    범위를 넘는 목표는 그쪽으로 미는 힘이 되고, 그 힘은 command()에서 최대 토크로 막힌다.
  for (std::size_t i = 0; i < kJointCount; ++i) {
    last_action_[i] = std::clamp(output_[i], -kActionClip, kActionClip);
    target_[i] = q[i] + last_action_[i];
  }
  has_target_ = true;

  // 4. 다 일어났는가: 똑바로 서 있고 다리가 기준 자세 근처인 것이 이어져야 한다.
  //    몸통 높이는 알 수 없어서 쓰지 않는다. 다리 관절을 보는 것은 앉거나 무릎 꿇은 것을 걸러내기 위해서이다.
  //    각속도는 보지 않는다. 로봇에서는 일어선 뒤에도 몸이 계속 움직여(기울기 1°, 다리 6°인데 각속도 133°/s, 2026-12-29)
  //    "멈춤"을 기다리면 끝나지 않았다. B-Human도 멈춤을 보지 않고, 시뮬레이션에서도 자세만 보고 넘겨서 넘어진 적이 없다.
  //    기울기가 작게 이어진다는 것이 이미 몸이 크게 돌고 있지 않다는 뜻이다.
  const float tilt = std::acos(std::clamp(std::cos(in.roll) * std::cos(in.pitch), -1.f, 1.f));
  const float gyro = std::sqrt(in.gyro[0] * in.gyro[0] + in.gyro[1] * in.gyro[1] + in.gyro[2] * in.gyro[2]);
  float leg = 0.f;
  for (std::size_t i = kFirstLeg; i < kJointCount; ++i) leg = std::max(leg, std::fabs(in.q[i] - kOffset[i]));
  last_tilt_ = tilt;
  last_gyro_ = gyro;
  last_leg_ = leg;
  const bool good = tilt < settings_.done_tilt_rad && leg < settings_.done_leg_rad;
  good_steps_ = good ? good_steps_ + 1 : 0;
  if (good_steps_ >= stepsFor(settings_.done_hold_s)) done_ = true;

  // 기록: 0.2초(10번)마다 한 줄. 구간 안의 각속도는 가장 작은 값과 큰 값을 남긴다(떨림은 한 순간의 값으로는 안 보인다).
  if (window_steps_ == 0 || gyro < window_.gyro_min) window_.gyro_min = gyro;
  if (window_steps_ == 0 || gyro > window_.gyro_max) {
    window_.gyro_max = gyro;
    window_.gyro_at_max = in.gyro;
  }
  if (++window_steps_ >= kTraceSteps) {
    window_.tilt = tilt;
    window_.leg = leg;
    if (trace_count_ < kGetUpTraceMax) trace_[trace_count_++] = window_;
    window_steps_ = 0;
    window_ = {};
  }

  // 5. 시간 안에 다 일어나지 못하면 실패이다. 한 번 다 일어난 뒤에는 실패가 되지 않는다.
  if (!done_ && steps_ >= stepsFor(settings_.timeout_s)) failed_ = true;
  return true;
}

// B-Human은 fast 일어나기를 토크로 보낸다: kp 0, 토크 = kp × (목표 − 지금 각도)를 최대 토크로 자른 값.
// 우리는 위치 명령으로 같은 토크가 나오게 한다. 펌웨어가 내는 토크는 kp × (보낸 각도 − 지금 각도) − kd × 속도이므로,
// 보낸 각도를 "지금 각도 + (목표 − 지금 각도)를 ±(최대 토크 ÷ kp)로 자른 값"으로 정하면 결과가 같다.
// 지금 로봇에서 확인된 길(각도, kp, kd)만 쓰려는 것이다. 매 제어 주기에 새로 잰 각도로 다시 계산한다.
JointCommand GetUp::command(const JointArray& measured) const {
  JointCommand command;
  command.kp = kKp;
  command.kd = kKd;
  for (std::size_t i = 0; i < kJointCount; ++i) {
    const float reach = kMaxTorque[i] / kKp[i];
    command.q[i] = has_target_ ? measured[i] + std::clamp(target_[i] - measured[i], -reach, reach) : measured[i];
  }
  return command;
}
