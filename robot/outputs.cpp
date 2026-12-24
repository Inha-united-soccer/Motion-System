#include "robot/outputs.h"

#include <spawn.h>
#include <sys/wait.h>

#include <chrono>
#include <csignal>
#include <cstring>

#include "robot/common.h"

extern char** environ;

Outputs::Outputs(const Config& config) : config_(config) {
  light_.Init();
  thread_ = std::thread([this] { loop(); });
}

Outputs::~Outputs() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_ = true;
  }
  wake_.notify_one();
  thread_.join();
  checkPlayer(true);
  light_.StopLEDLightControl();
}

void Outputs::show(MotionState state) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    next_ = state;
  }
  wake_.notify_one();
}

void Outputs::loop() {
  std::unique_lock<std::mutex> lock(mutex_);
  while (!stop_) {
    wake_.wait_for(lock, std::chrono::milliseconds(200), [this] { return stop_ || next_; });
    const auto state = next_;
    next_.reset();
    lock.unlock();
    checkPlayer(state.has_value());
    if (state) apply(*state);
    lock.lock();
  }
}

void Outputs::apply(MotionState state) {
  const auto color = [this](const Rgb& c) { return light_.SetLEDLightColor(c.r, c.g, c.b); };
  int answer = 0;
  switch (state) {
    case MotionState::kEmergency:
      logLine("상태: 비상");
      answer = light_.StopLEDLightControl();  // 펌웨어의 파란색으로 돌아간다
      break;
    case MotionState::kLimp:
      logLine("상태: 힘 없음");
      answer = color(config_.led_limp);
      play("sounds/custom_mode.wav");
      break;
    case MotionState::kPrepare:
      logLine("상태: 준비 자세");
      answer = color(config_.led_prepare);
      play("sounds/custom_stand.wav");
      break;
    case MotionState::kPolicy:
      logLine("상태: 정책 실행");
      answer = color(config_.led_policy);
      play("sounds/motion_start.wav");
      break;
  }
  if (answer != 0) logLine("주의: LED 요청 실패 (응답 %d)", answer);
}

void Outputs::play(const char* file) {
  const char* const args[] = {"paplay", file, nullptr};
  if (const int error = posix_spawnp(&player_, "paplay", nullptr, nullptr, const_cast<char* const*>(args), environ)) {
    player_ = -1;
    logLine("주의: 소리를 낼 수 없습니다 (paplay: %s)", std::strerror(error));
  }
}

// 끝난 paplay를 정리한다. stop_playing이면 아직 나오는 소리를 끊는다.
void Outputs::checkPlayer(bool stop_playing) {
  if (player_ < 0) return;
  if (stop_playing) kill(player_, SIGTERM);
  int status = 0;
  if (waitpid(player_, &status, stop_playing ? 0 : WNOHANG) != player_) return;
  player_ = -1;
  if (!stop_playing && status != 0) logLine("주의: 소리를 내지 못했습니다. 스피커와 pulseaudio를 확인하세요.");
}
