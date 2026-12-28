#include "robot/joint_io.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include <booster/idl/b1/LowCmd.h>
#include <booster/idl/b1/LowState.h>
#include <booster/robot/b1/b1_api_const.hpp>
#include <booster/robot/channel/channel_publisher.hpp>
#include <booster/robot/channel/channel_subscriber.hpp>

using booster_interface::msg::LowCmd;
using booster_interface::msg::LowState;

namespace {

// 관절이 22개이고 모든 값이 숫자일 때만 true.
bool readState(const LowState& message, JointState* state) {
  const auto& motors = message.motor_state_serial();
  if (motors.size() != kJointCount) return false;
  for (std::size_t i = 0; i < kJointCount; ++i) {
    state->q[i] = motors[i].q();
    state->dq[i] = motors[i].dq();
  }
  const auto& imu = message.imu_state();
  state->roll = imu.rpy()[0];
  state->pitch = imu.rpy()[1];
  state->yaw = imu.rpy()[2];
  state->gyro = imu.gyro();

  const auto finite = [](float value) { return std::isfinite(value); };
  return std::all_of(state->q.begin(), state->q.end(), finite) && std::all_of(state->dq.begin(), state->dq.end(), finite) &&
         finite(state->roll) && finite(state->pitch) && finite(state->yaw) &&
         std::all_of(state->gyro.begin(), state->gyro.end(), finite);
}

}  // namespace

struct JointStateListener::Impl {
  explicit Impl(Handler h)
      : handler(std::move(h)), subscriber(booster::robot::b1::kTopicLowState, [this](const void* data) {
          JointState state;
          handler(readState(*static_cast<const LowState*>(data), &state) ? &state : nullptr);
        }) {
    subscriber.InitChannel();
  }

  Handler handler;
  booster::robot::ChannelSubscriber<LowState> subscriber;
};

JointStateListener::JointStateListener(Handler handler) : impl_(std::make_unique<Impl>(std::move(handler))) {}
JointStateListener::~JointStateListener() = default;

struct JointCommandSender::Impl {
  Impl() : publisher(booster::robot::b1::kTopicJointCtrl) {
    publisher.InitChannel();
    message.cmd_type(booster_interface::msg::CmdType::SERIAL);
    message.motor_cmd().resize(kJointCount);
  }

  booster::robot::ChannelPublisher<LowCmd> publisher;
  LowCmd message;
};

JointCommandSender::JointCommandSender() : impl_(std::make_unique<Impl>()) {}
JointCommandSender::~JointCommandSender() = default;

void JointCommandSender::send(const JointCommand& command) {
  for (std::size_t i = 0; i < kJointCount; ++i) {
    auto& motor = impl_->message.motor_cmd()[i];
    motor.q(command.q[i]);
    motor.kp(command.kp[i]);
    motor.kd(command.kd[i]);
    motor.weight(0.f);  // 우리 로봇에서 돌던 booster_deploy와 같다
  }
  impl_->publisher.Write(&impl_->message);
}

struct JointCommandListener::Impl {
  explicit Impl(Handler h)
      : handler(std::move(h)), subscriber(booster::robot::b1::kTopicJointCtrl, [this](const void* data) {
          const auto& motors = static_cast<const LowCmd*>(data)->motor_cmd();
          handler(motors.size() == kJointCount &&
                  std::all_of(motors.begin(), motors.end(), [](const auto& motor) { return motor.kp() == 0.f; }));
        }) {
    subscriber.InitChannel();
  }

  Handler handler;
  booster::robot::ChannelSubscriber<LowCmd> subscriber;
};

JointCommandListener::JointCommandListener(Handler handler) : impl_(std::make_unique<Impl>(std::move(handler))) {}
JointCommandListener::~JointCommandListener() = default;
