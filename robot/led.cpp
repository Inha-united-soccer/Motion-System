#include "robot/led.h"

#include <booster/robot/device/light/light_control_client.hpp>

struct Led::Impl {
  booster::robot::light::LightControlClient client;
};

Led::Led() : impl_(std::make_unique<Impl>()) { impl_->client.Init(); }
Led::~Led() = default;

int Led::setColor(Rgb color) { return impl_->client.SetLEDLightColor(color.r, color.g, color.b); }
int Led::release() { return impl_->client.StopLEDLightControl(); }
