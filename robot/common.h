#pragma once
#include <optional>
#include <string>
#include <vector>

#include <booster/idl/b1/ButtonEvent.h>
#include <booster/idl/b1/LowCmd.h>
#include <booster/idl/b1/LowState.h>
#include <booster/robot/b1/b1_api_const.hpp>
#include <booster/robot/b1/b1_loco_client.hpp>
#include <booster/robot/channel/channel_factory.hpp>
#include <booster/robot/channel/channel_publisher.hpp>
#include <booster/robot/channel/channel_subscriber.hpp>

#include "core/config.h"
#include "core/types.h"

using booster::robot::ChannelFactory;
using booster::robot::ChannelPublisher;
using booster::robot::ChannelSubscriber;
using booster::robot::b1::B1LocoClient;
using booster_interface::msg::ButtonEventMsg;
using booster_interface::msg::LowCmd;
using booster_interface::msg::LowState;

double now();  // 초. 거꾸로 가지 않는 시계

// 시각을 붙여 한 줄 출력한다.
void logLine(const char* format, ...) __attribute__((format(printf, 1, 2)));

// 지금 폴더의 config/motion.cfg를 읽는다. 잘못됐으면 이유를 출력하고 프로그램을 끝낸다.
Config loadConfig();

// 이 스레드와, 이후 이 스레드가 만드는 스레드를 정해진 코어에서만 돌린다.
void useCores(const std::vector<int>& cores);
inline const std::vector<int> kOtherCores{0, 1, 2, 3};
constexpr int kControlCore = 4, kReceiveCore = 5;

std::optional<RobotMode> readMode(B1LocoClient& client);

// DAMP가 확인될 때까지 최대 3초 동안 요청한다. 확인되면 true.
bool changeToDamping(B1LocoClient& client);
const char* modeName(RobotMode mode);
