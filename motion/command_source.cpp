#include "motion/command_source.h"

#include <cmath>

namespace {

float wrapToPi(float angle) { return std::remainder(angle, 2.f * static_cast<float>(M_PI)); }

// 값의 크기에는 제한을 두지 않는다. 숫자가 아닌 값(무한대 포함)만 버린다.
bool usable(float value) { return std::isfinite(value); }

// 3e38 같은 값은 계산 도중 넘쳐서 숫자가 아닌 값이 되고 정책을 멈추게 한다. 그런 값만 방향은 그대로 두고 거리를 줄인다.
// 정책이 3 m까지만 보므로 걷는 방법은 달라지지 않는다. 경기장 안의 거리는 건드리지 않는다.
constexpr double kOverflowGuard = 1000.0;  // m
void guardOverflow(float* x, float* y) {
  const double distance = std::hypot(static_cast<double>(*x), static_cast<double>(*y));
  if (distance <= kOverflowGuard) return;
  *x = static_cast<float>(*x * (kOverflowGuard / distance));
  *y = static_cast<float>(*y * (kOverflowGuard / distance));
}

// 최근에 온 값인가. 시각이 지금보다 앞선 값은 믿지 않는다.
bool fresh(double time, double now, double timeout) { return time >= 0 && now >= time && now - time <= timeout; }

}  // namespace

GetUpSignal CommandSource::getUpSignal(const Joystick& joystick, const TopicInput& topics, double now) {
  GetUpSignal signal;
  // BT: 걷기·킥 값이 쓸 수 있는 값인지와 상관없이, 최근에 온 메시지의 허락만 본다.
  signal.allowed = topics.goal_getup && fresh(topics.goal_time, now, settings_.timeout_s);
  // 조이스틱: 떼어져 있는 것을 본 다음에 눌린 것만 "누른 순간"이다.
  const bool down = joystick.connected && joystick.rb;
  signal.pressed = down && rb_released_;
  rb_released_ = joystick.connected && !joystick.rb;
  return signal;
}

MotionCommand CommandSource::choose(const Joystick& joystick, const TopicInput& topics, float yaw, double now) {
  MotionCommand command;
  source_ = Source::kNone;

  // 1. 조이스틱
  const auto stick = [this](float value) { return std::fabs(value) < settings_.deadzone ? 0.f : value; };
  const float forward = stick(joystick.move_forward), left = stick(joystick.move_left), turn = stick(joystick.aim_left);
  const bool pressed = joystick.connected && (settings_.kick_button == "lb"   ? joystick.lb
                                              : settings_.kick_button == "rb" ? joystick.rb
                                              : settings_.kick_button == "lt" ? joystick.lt
                                                                              : joystick.rt);
  if (pressed && !kick_was_pressed_) {
    // 누르는 순간 오른쪽 스틱을 민 방향으로 찬다. 덜 밀었으면 앞이다.
    const bool aimed = std::hypot(joystick.aim_forward, joystick.aim_left) >= settings_.kick_deadzone;
    kick_direction_ = yaw + (aimed ? std::atan2(joystick.aim_left, joystick.aim_forward) : 0.f);
  }
  kick_was_pressed_ = pressed;
  if (pressed) {
    command.kick = true;
    command.kick_once = true;
    command.kick_theta = wrapToPi(kick_direction_ - yaw);
    source_ = Source::kJoystick;
    return command;  // 누르고 있는 동안에는 스틱으로 걷지 않는다
  }
  if (joystick.connected && (forward != 0 || left != 0 || turn != 0)) {
    command.x = forward * settings_.max_x;
    command.y = left * settings_.max_y;
    command.theta = turn * settings_.max_theta;
    source_ = Source::kJoystick;
    return command;
  }

  // 2. BT 토픽. 걷기와 킥이 한 토픽으로 온다.
  if (fresh(topics.goal_time, now, settings_.timeout_s) && usable(topics.goal_x) && usable(topics.goal_y) &&
      usable(topics.goal_theta)) {
    if (topics.goal_kick) {
      // 킥: theta가 찰 방향이다. 걷기 목표는 0 0 0으로 두어, 공이 안 보여 차지 못하는 동안은 제자리에 선다.
      command.kick = true;
      command.kick_theta = topics.goal_theta;
    } else {
      command.x = topics.goal_x;
      command.y = topics.goal_y;
      command.theta = topics.goal_theta;
      guardOverflow(&command.x, &command.y);
    }
    source_ = Source::kTopic;
  }

  // 3. 아무것도 없으면 0 0 0 그대로이다.
  return command;
}
