#pragma once
#include <array>
#include <cstddef>
#include <cstdint>

constexpr std::size_t kJointCount = 22;
using JointArray = std::array<float, kJointCount>;

// 숫자는 모두 Booster SDK와 같다.
enum class RobotMode { kUnknown = -1, kDamping = 0, kPrepare = 1, kWalking = 2, kCustom = 3, kSoccer = 4 };
enum class Button { kF1 = 0, kStand = 1, kWalk = 2 };
enum class ButtonEvent { kPressDown = 0, kPressUp = 1, kLongPressStart = 5 };  // 나머지 이벤트는 쓰지 않는다

struct JointCommand {
  JointArray q{}, kp{}, kd{};  // q는 rad
};

struct Rgb {
  uint8_t r, g, b;
};
