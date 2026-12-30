#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

#include "robot/joint_io.h"

namespace motion_input {
inline bool validState(const JointState& state) {
  const auto finite = [](float value) { return std::isfinite(value); };
  return std::all_of(state.q.begin(), state.q.end(), finite) && std::all_of(state.dq.begin(), state.dq.end(), finite) &&
         finite(state.roll) && finite(state.pitch) && finite(state.yaw) &&
         std::all_of(state.gyro.begin(), state.gyro.end(), finite);
}

inline bool finite(double a, double b, double c) { return std::isfinite(a) && std::isfinite(b) && std::isfinite(c); }

// double을 float로 줄인다. float에 담을 수 없게 큰 값은 float의 가장 큰 값으로 둔다(무한대가 되지 않게).
inline float narrow(double value) {
  constexpr double kMax = std::numeric_limits<float>::max();
  return static_cast<float>(std::clamp(value, -kMax, kMax));
}

}  // namespace motion_input
