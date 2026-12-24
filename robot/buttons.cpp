#include "robot/buttons.h"

#include <utility>

#include <booster/idl/b1/ButtonEvent.h>
#include <booster/robot/channel/channel_subscriber.hpp>

using booster_interface::msg::ButtonEventMsg;

struct ButtonListener::Impl {
  Impl(const std::string& topic, Handler h)
      : handler(std::move(h)), subscriber(topic, [this](const void* data) {
          const auto& message = *static_cast<const ButtonEventMsg*>(data);
          handler(message.button(), static_cast<int>(message.event()));
        }) {
    subscriber.InitChannel();
  }

  Handler handler;
  booster::robot::ChannelSubscriber<ButtonEventMsg> subscriber;
};

ButtonListener::ButtonListener(const std::string& topic, Handler handler)
    : impl_(std::make_unique<Impl>(topic, std::move(handler))) {}
ButtonListener::~ButtonListener() = default;
