#include "motion/command_source.h"

#include <cmath>

namespace {

float wrapToPi(float angle) { return std::remainder(angle, 2.f * static_cast<float>(M_PI)); }

// 토픽으로 온 값이 쓸 만한가. 숫자가 아니거나 말이 안 되게 큰 값(10 m, 10 rad 초과)은 버린다.
// 아주 큰 값은 계산 도중 숫자가 아닌 값이 되어 정책을 멈추게 한다.
bool sane(float value) { return std::isfinite(value) && std::fabs(value) <= 10.f; }

// 최근에 온 값인가. 시각이 지금보다 앞선 값은 믿지 않는다.
bool fresh(double time, double now, double timeout) { return time >= 0 && now >= time && now - time <= timeout; }

}  // namespace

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

  // 2. BT 토픽. 목표와 킥은 따로 본다.
  if (fresh(topics.goal_time, now, settings_.timeout_s) && sane(topics.goal_x) && sane(topics.goal_y) &&
      sane(topics.goal_theta)) {
    command.x = topics.goal_x;
    command.y = topics.goal_y;
    command.theta = topics.goal_theta;
    source_ = Source::kTopic;
  }
  if (topics.kick && fresh(topics.kick_time, now, settings_.timeout_s) && sane(topics.kick_theta)) {
    command.kick = true;
    command.kick_theta = topics.kick_theta;
    source_ = Source::kTopic;
  }

  // 3. 아무것도 없으면 0 0 0 그대로이다.
  return command;
}
