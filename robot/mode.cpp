#include "robot/mode.h"

#include <unistd.h>

#include <exception>
#include <string>

#include <booster/robot/b1/b1_api_const.hpp>
#include <booster/robot/b1/b1_loco_client.hpp>

#include "common/log.h"

const char* modeName(RobotMode mode) {
  switch (mode) {
    case RobotMode::kDamping: return "DAMP";
    case RobotMode::kPrepare: return "PREP";
    case RobotMode::kWalking: return "WALK";
    case RobotMode::kCustom: return "CUSTOM";
    case RobotMode::kSoccer: return "SOCCER";
    default: return "알 수 없음";
  }
}

struct ModeClient::Impl {
  booster::robot::b1::B1LocoClient client;
};

ModeClient::ModeClient() : impl_(std::make_unique<Impl>()) { impl_->client.Init(); }
ModeClient::~ModeClient() = default;

std::optional<RobotMode> ModeClient::read() {
  booster::robot::b1::GetModeResponse response;
  try {
    if (impl_->client.GetMode(response) != 0) return std::nullopt;
  } catch (const std::exception& error) {  // 응답 내용이 깨져 있으면 SDK가 예외를 던진다
    logLine("주의: 로봇 모드 응답이 잘못됐습니다 (%s)", error.what());
    return std::nullopt;
  }
  return static_cast<RobotMode>(response.mode_);
}

int ModeClient::change(RobotMode mode) {
  return impl_->client.ChangeMode(static_cast<booster::robot::RobotMode>(mode));
}

bool ModeClient::changeToDamping() {
  const double deadline = now() + 3.0;
  do {
    change(RobotMode::kDamping);
    usleep(50000);
    if (read() == RobotMode::kDamping) return true;
  } while (now() < deadline);
  logLine("주의: DAMP로 바꾸지 못했습니다. 리모컨 LT+BACK을 누르세요.");
  return false;
}

int ModeClient::setCustomEntryPolicy(int policy) {
  // SDK의 SetCustomModeEntryPolicy와 같다. 번호로 부르면 이 함수가 없는 예전 SDK로도 빌드된다.
  const auto api = static_cast<booster::robot::b1::LocoApiId>(2056);
  return impl_->client.SendApiRequest(api, "{\"policy\":" + std::to_string(policy) + "}");
}
