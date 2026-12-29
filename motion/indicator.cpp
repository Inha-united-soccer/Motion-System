#include "motion/indicator.h"

#include <chrono>

#include "common/log.h"

StateIndicator::StateIndicator(const Config& config) : config_(config) {
  thread_ = std::thread([this] { loop(); });
}

StateIndicator::~StateIndicator() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_ = true;
  }
  wake_.notify_one();
  thread_.join();
  sound_.stop();
  led_.release();
}

void StateIndicator::show(MotionState state) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    next_ = state;
  }
  wake_.notify_one();
}

void StateIndicator::loop() {
  std::unique_lock<std::mutex> lock(mutex_);
  while (!stop_) {
    wake_.wait_for(lock, std::chrono::milliseconds(200), [this] { return stop_ || next_; });
    const auto state = next_;
    next_.reset();
    lock.unlock();
    if (state) {
      sound_.stop();  // 상태가 바뀌면 앞 상태의 소리는 끊는다
      apply(*state);
    } else {
      sound_.check();
    }
    lock.lock();
  }
}

void StateIndicator::apply(MotionState state) {
  int answer = 0;
  switch (state) {
    case MotionState::kEmergency:
      logLine("상태: 비상");
      answer = led_.release();  // 펌웨어의 파란색으로 돌아간다
      break;
    case MotionState::kLimp:
      logLine("상태: 힘 없음");
      answer = led_.setColor(config_.led_limp);
      sound_.play("sounds/custom_mode.wav");
      break;
    case MotionState::kPrepare:
      logLine("상태: 준비 자세");
      answer = led_.setColor(config_.led_prepare);
      sound_.play("sounds/custom_stand.wav");
      break;
    case MotionState::kPolicy:
      logLine("상태: 정책 실행");
      answer = led_.setColor(config_.led_policy);
      sound_.play("sounds/motion_start.wav");
      break;
    case MotionState::kFall:
      logLine("상태: 넘어짐");
      answer = led_.setColor(config_.led_limp);  // 힘 없음과 같은 색. 음성은 없다
      break;
    case MotionState::kFallen:
      logLine("상태: 넘어져 누움");
      answer = led_.setColor(config_.led_limp);    // 힘 없음과 같은 색. 음성은 없다
      break;
    case MotionState::kGetUp:
      logLine("상태: 일어나기");
      answer = led_.setColor(config_.led_policy);  // 정책 실행과 같은 색. 음성은 없다
      break;
  }
  if (answer != 0) logLine("주의: LED 요청 실패 (응답 %d)", answer);
}
