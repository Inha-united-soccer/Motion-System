#pragma once

#include <algorithm>
#include <cstdint>
#include <stdexcept>

// ROS 시간은 멈출 수 있다. 정지 중에는 센서의 수명과 다음 추론 시각도 그대로 둔다.
class SimTime {
 public:
  static constexpr int64_t kStateTimeout = 100'000'000;
  // Custom 진입 직후 지지대 위에서 보낸 첫 힘 없음 명령에만 적용한다.
  static constexpr int64_t kFirstFeedbackTimeout = 500'000'000;
  static constexpr int64_t kModeTimeout = 2'000'000'000;
  static constexpr int64_t kPeriod = 20'000'000;

  void observe(int64_t ns) {
    if (ns < clock_) throw std::runtime_error("Simulation clock rewound");
    clock_ = ns;
    if (active_ && ns - sample_ >= kStateTimeout) throw std::runtime_error("Simulation LowState timeout");
    if (first_limp_ >= 0 && !active_ && ns - first_limp_ >= kFirstFeedbackTimeout)
      throw std::runtime_error("Simulation first LowState feedback timeout");
    if ((active_ || first_limp_ >= 0) && !modeFresh()) throw std::runtime_error("Simulation mode timeout");
    if (requested_ >= 0 && first_limp_ < 0 && !active_ && ns - requested_ >= kModeTimeout)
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
  // 첫 DDS 쓰기 전의 표본으로는 관절 감시를 시작하지 않는다. 두 번째 명령부터는
  // 정책 준비 여부와 상관없이 매 표본에 100 ms를 적용하며, 다시 기동 상태로 돌아갈 수 없다.
  void firstLimp() {
    if (active_ || first_limp_ >= 0 || !sample_ || sample_ != clock_)
      throw std::logic_error("Invalid initial limp command");
    first_limp_ = sample_;
  }
  void activate() {
    if (first_limp_ >= 0 && sample_ <= first_limp_) throw std::logic_error("Expected fresh device feedback");
    active_ = true;
  }
  bool active() const { return active_; }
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
  int64_t first_limp_ = -1, clock_ = 0, sample_ = 0, next_ = 0, requested_ = -1, mode_ = -1;
};
