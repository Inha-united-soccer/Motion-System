#pragma once

#include <algorithm>
#include <cstdint>
#include <stdexcept>

// ROS 시간은 멈출 수 있다. 정지 중에는 센서의 수명과 다음 추론 시각도 그대로 둔다.
class SimTime {
 public:
  static constexpr int64_t kStateTimeout = 100'000'000;
  static constexpr int64_t kModeTimeout = 2'000'000'000;
  static constexpr int64_t kPeriod = 20'000'000;

  void observe(int64_t ns) {
    if (ns < clock_) throw std::runtime_error("Simulation clock rewound");
    clock_ = ns;
    if (active_ && ns - sample_ >= kStateTimeout) throw std::runtime_error("Simulation LowState timeout");
    if (active_ && !modeFresh()) throw std::runtime_error("Simulation mode timeout");
    if (requested_ >= 0 && !active_ && ns - requested_ >= kModeTimeout)
      throw std::runtime_error("Simulation Custom response timeout");
  }
  void mode() { mode_ = clock_; }
  bool modeFresh() const { return mode_ >= 0 && clock_ - mode_ < kModeTimeout; }
  void request() { requested_ = clock_; }
  bool sample() {
    if (clock_ == sample_) return false;
    if (active_) max_gap = std::max(max_gap, clock_ - sample_);
    sample_ = clock_;
    return true;
  }
  void activate() { active_ = true; }
  double seconds() const { return static_cast<double>(clock_) * 1e-9; }
  int64_t ns() const { return clock_; }

  // 20 ms의 정수 눈금에 맞춘다. 빠진 눈금을 세되 한 표본에 한 번만 실행한다.
  void startPolicy() { next_ = clock_; }
  bool policyDue() {
    if (clock_ < next_) return false;
    const auto skip = (clock_ - next_) / kPeriod;
    missed += skip;
    next_ += (skip + 1) * kPeriod;
    ++steps;
    return true;
  }
  int64_t max_gap = 0;
  uint64_t steps = 0, missed = 0;

 private:
  bool active_ = false;
  int64_t clock_ = 0, sample_ = 0, next_ = 0, requested_ = -1, mode_ = -1;
};
