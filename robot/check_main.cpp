// 로봇의 버튼, 관절, LED를 하나씩 확인한다. 관절 명령과 모드 변경은 보내지 않는다.
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <string>

#include <booster/robot/device/light/light_control_client.hpp>

#include "core/prepare.h"
#include "robot/common.h"

namespace {

constexpr float kToDeg = 180.f / static_cast<float>(M_PI);

int checkButtons(const std::string& topic) {
  static const char* const kButtons[] = {"F1", "STAND", "WALK"};
  static const char* const kEvents[] = {"PRESS_DOWN",   "PRESS_UP",         "SINGLE_CLICK",    "DOUBLE_CLICK",
                                        "TRIPLE_CLICK", "LONG_PRESS_START", "LONG_PRESS_HOLD", "LONG_PRESS_END"};
  double last = now();
  ChannelSubscriber<ButtonEventMsg> subscriber(topic, [&](const void* data) {
    const auto& m = *static_cast<const ButtonEventMsg*>(data);
    const int button = m.button(), event = static_cast<int>(m.event());
    const double t = now();
    logLine("버튼 %d(%s)  이벤트 %d(%s)  앞 이벤트에서 %.2f초", button, button >= 0 && button < 3 ? kButtons[button] : "?",
            event, event >= 0 && event < 8 ? kEvents[event] : "?", t - last);
    last = t;
  });
  subscriber.InitChannel();
  logLine("%s 신호를 기다립니다. 버튼을 눌러 보세요. 끝내기: Ctrl+C", topic.c_str());
  for (;;) pause();
}

int checkJoints() {
  std::mutex mutex;
  LowState latest;
  int count = 0;
  double last = 0, longest = 0;
  ChannelSubscriber<LowState> subscriber(booster::robot::b1::kTopicLowState, [&](const void* data) {
    std::lock_guard<std::mutex> lock(mutex);
    latest = *static_cast<const LowState*>(data);
    const double t = now();
    if (last > 0) longest = std::max(longest, t - last);
    last = t;
    ++count;
  });
  subscriber.InitChannel();
  B1LocoClient client;
  client.Init();

  double start = now();
  for (;;) {
    usleep(500000);
    const auto mode = readMode(client);
    std::unique_lock<std::mutex> lock(mutex);
    LowState state = latest;
    const double hz = count / (now() - start), gap = longest;
    const int received = count;
    count = 0;
    longest = 0;
    start = now();
    lock.unlock();

    std::printf("\n모드 %s", modeName(mode.value_or(RobotMode::kUnknown)));
    if (received == 0) {
      std::printf("  관절 상태가 들어오지 않습니다.\n");
      std::fflush(stdout);
      continue;
    }
    const auto& imu = state.imu_state();
    const auto& motors = state.motor_state_serial();
    std::printf("  수신 %.0f Hz, 가장 긴 간격 %.1f ms\n기울기 좌우 %.1f° 앞뒤 %.1f°  각속도 %.1f %.1f %.1f °/s\n관절 %zu개\n",
                hz, gap * 1000, imu.rpy()[0] * kToDeg, imu.rpy()[1] * kToDeg, imu.gyro()[0] * kToDeg,
                imu.gyro()[1] * kToDeg, imu.gyro()[2] * kToDeg, motors.size());
    for (std::size_t i = 0; i < std::min(motors.size(), kJointCount); ++i) {
      const auto& joint = kJoints[i];
      std::printf("  %2zu %-21s %7.1f°   (범위 %.0f ~ %.0f°)\n", i, joint.name, motors[i].q() * kToDeg,
                  joint.min * kToDeg, joint.max * kToDeg);
    }
    std::fflush(stdout);
  }
}

int checkLed(int r, int g, int b) {
  booster::robot::light::LightControlClient light;
  light.Init();
  sleep(1);  // 통신이 연결될 시간
  logLine("LED %d %d %d를 3초 켭니다. 응답 %d", r, g, b, light.SetLEDLightColor(r, g, b));
  sleep(3);
  logLine("펌웨어 색으로 돌려줍니다. 응답 %d", light.StopLEDLightControl());
  sleep(1);
  return 0;
}

int usage() {
  std::puts("사용법 (motion_system 폴더에서):\n"
            "  ./build/motion_check buttons [--topic 신호이름]\n"
            "  ./build/motion_check joints\n"
            "  ./build/motion_check led 빨강 초록 파랑   (0~255)");
  return 1;
}

}  // namespace

int main(int argc, char** argv) {
  const std::string command = argc > 1 ? argv[1] : "";
  const bool buttons = command == "buttons" && (argc == 2 || (argc == 4 && std::string(argv[2]) == "--topic"));
  const bool led = command == "led" && argc == 5;
  if (!buttons && !led && !(command == "joints" && argc == 2)) return usage();

  int color[3] = {0, 0, 0};
  for (int i = 0; led && i < 3; ++i) {
    char* end;
    const long value = std::strtol(argv[i + 2], &end, 10);
    if (end == argv[i + 2] || *end || value < 0 || value > 255) return usage();
    color[i] = static_cast<int>(value);
  }

  const Config config = loadConfig();
  useCores(kOtherCores);
  ChannelFactory::Instance()->Init(0, config.network);
  if (buttons) return checkButtons(argc == 4 ? argv[3] : config.button_topic);
  if (led) return checkLed(color[0], color[1], color[2]);
  return checkJoints();
}
