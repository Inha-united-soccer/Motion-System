#pragma once
#include <array>
#include <cstddef>
#include <cstdint>

constexpr std::size_t kJointCount = 22;
using JointArray = std::array<float, kJointCount>;

// 숫자는 모두 Booster SDK와 같다.
enum class RobotMode { kUnknown = -1, kDamping = 0, kPrepare = 1, kWalking = 2, kCustom = 3, kSoccer = 4 };
enum class Button { kF1 = 0, kStand = 1, kWalk = 2 };
// 길게 누르면 1.5초쯤에 kLongPressStart, 그 뒤 누르고 있는 동안 0.5초쯤마다 kLongPressHold, 뗄 때 kLongPressEnd가 온다.
enum class ButtonEvent { kPressDown = 0, kPressUp = 1, kLongPressStart = 5, kLongPressHold = 6, kLongPressEnd = 7 };

struct JointCommand {
  JointArray q{}, kp{}, kd{};  // q는 rad
};

struct Rgb {
  uint8_t r, g, b;
};
