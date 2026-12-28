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

// 정책에 주는 명령. 모두 로봇 기준이다. x는 앞, y는 왼쪽, 각도는 왼쪽으로 도는 쪽이 +.
struct MotionCommand {
  float x = 0, y = 0, theta = 0;  // 목표까지 남은 거리(m)와 각도(rad). 모두 0이면 제자리에 선다
  bool kick = false;              // 보이는 공을 찬다
  float kick_theta = 0;           // 찰 방향(rad). 0이면 앞
  bool kick_once = false;         // 한 번 차거나 공을 놓치면, 킥 신호가 꺼졌다 켜질 때까지 다시 차지 않는다 (조이스틱)
};

// 조이스틱의 지금 상태. 스틱은 -1~1이고 부호는 로봇 기준으로 바꿔 둔다 (앞 +, 왼쪽 +).
struct Joystick {
  bool connected = false;                 // 신호를 받았고, 마지막 신호가 "빠짐"이 아니다
  float move_forward = 0, move_left = 0;  // 왼쪽 스틱
  float aim_forward = 0, aim_left = 0;    // 오른쪽 스틱
  bool lb = false, rb = false, lt = false, rt = false;
};
