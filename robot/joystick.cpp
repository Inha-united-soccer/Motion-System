#include "robot/joystick.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include <booster/idl/b1/RemoteControllerState.h>
#include <booster/robot/channel/channel_subscriber.hpp>

using booster_interface::msg::RemoteControllerState;

namespace {

constexpr uint32_t kRemoved = 0x606;  // 조이스틱이 빠졌다는 신호 (SDK의 RemoteControllerEvent::REMOVE)

// 펌웨어의 값은 앞으로 밀면 -1, 왼쪽으로 밀면 -1이다. 로봇 기준(앞 +, 왼쪽 +)으로 바꾼다.
// 숫자가 아닌 값이 있으면 false.
bool readJoystick(const RemoteControllerState& message, Joystick* joystick) {
  *joystick = Joystick{};
  if (message.event() == kRemoved) return true;
  const float axes[] = {message.lx(), message.ly(), message.rx(), message.ry()};
  if (!std::all_of(std::begin(axes), std::end(axes), [](float v) { return std::isfinite(v); })) return false;
  const auto flip = [](float v) { return std::clamp(0.f - v, -1.f, 1.f); };  // 0은 -0이 아니라 0으로 둔다
  joystick->connected = true;
  joystick->move_left = flip(axes[0]);
  joystick->move_forward = flip(axes[1]);
  joystick->aim_left = flip(axes[2]);
  joystick->aim_forward = flip(axes[3]);
  joystick->lb = message.lb();
  joystick->rb = message.rb();
  joystick->lt = message.lt();
  joystick->rt = message.rt();
  return true;
}

}  // namespace

struct JoystickListener::Impl {
  Impl(const std::string& topic, Handler h)
      : handler(std::move(h)), subscriber(topic, [this](const void* data) {
          Joystick joystick;
          if (readJoystick(*static_cast<const RemoteControllerState*>(data), &joystick)) handler(joystick);
        }) {
    subscriber.InitChannel();
  }

  Handler handler;
  booster::robot::ChannelSubscriber<RemoteControllerState> subscriber;
};

JoystickListener::JoystickListener(const std::string& topic, Handler handler)
    : impl_(std::make_unique<Impl>(topic, std::move(handler))) {}
JoystickListener::~JoystickListener() = default;
