#pragma once
#include <condition_variable>
#include <mutex>
#include <optional>
#include <thread>

#include "common/config.h"
#include "motion/motion_state.h"
#include "robot/led.h"
#include "robot/sound.h"

// 상태가 바뀌면 LED 색과 음성으로 알린다.
class StateIndicator {
 public:
  explicit StateIndicator(const Config& config);
  ~StateIndicator();  // LED를 펌웨어에 돌려준다

  // 바로 돌아온다. LED와 소리는 다른 스레드가 낸다. 스피커가 없어도 기록만 남기고 계속한다.
  void show(MotionState state);

 private:
  void loop();
  void apply(MotionState state);

  const Config config_;
  Led led_;
  Sound sound_;  // loop 스레드만 쓴다

  std::mutex mutex_;
  std::condition_variable wake_;
  std::optional<MotionState> next_;
  bool stop_ = false;
  std::thread thread_;
};
