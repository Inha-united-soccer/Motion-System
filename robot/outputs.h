#pragma once
#include <sys/types.h>

#include <condition_variable>
#include <mutex>
#include <optional>
#include <thread>

#include <booster/robot/device/light/light_control_client.hpp>

#include "core/config.h"
#include "core/motion_state.h"

// 상태가 바뀌면 LED 색을 바꾸고 음성을 낸다.
class Outputs {
 public:
  explicit Outputs(const Config& config);
  ~Outputs();  // LED를 펌웨어에 돌려준다

  // 바로 돌아온다. LED와 소리는 다른 스레드가 낸다. 스피커가 없어도 기록만 남기고 계속한다.
  void show(MotionState state);

 private:
  void loop();
  void apply(MotionState state);
  void play(const char* file);
  void checkPlayer(bool stop_playing);

  const Config config_;
  booster::robot::light::LightControlClient light_;
  pid_t player_ = -1;  // 소리를 내고 있는 paplay

  std::mutex mutex_;
  std::condition_variable wake_;
  std::optional<MotionState> next_;
  bool stop_ = false;
  std::thread thread_;
};
