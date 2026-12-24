#include "robot/connect.h"

#include <booster/robot/channel/channel_factory.hpp>

void connectRobot(const std::string& network) { booster::robot::ChannelFactory::Instance()->Init(0, network); }
