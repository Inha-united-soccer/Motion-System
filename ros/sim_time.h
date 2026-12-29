#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>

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
    if (active_ && ns - sample_ >= kStateTimeout)
      timeout("Simulation LowState timeout", sample_, kStateTimeout);
    if (first_limp_ >= 0 && !active_ && ns - first_limp_ >= kFirstFeedbackTimeout)
      timeout("Simulation first LowState feedback timeout", first_limp_, kFirstFeedbackTimeout);
    if ((active_ || first_limp_ >= 0) && !modeFresh()) throw std::runtime_error("Simulation mode timeout");
    if (requested_ >= 0 && first_limp_ < 0 && !active_ && ns - requested_ >= kModeTimeout)
      throw std::runtime_error("Simulation Custom response timeout");
  }
  void mode() { mode_ = clock_; }
  bool modeFresh() const { return mode_ >= 0 && clock_ - mode_ < kModeTimeout; }
  void request() { requested_ = clock_; }
  bool sample() {
    if (clock_ == sample_) return false;
    // 처음 쓸 때 executor가 한동안 멈추면 대기열에 남은 센서와 /clock이
    // 엇갈릴 수 있다. 발행이 끝난 다음 두 시각 연속으로 새 표본이 있어야 한다.
    if (first_limp_ >= 0 && !active_) {
      if (written_ < 0 || clock_ <= written_ || clock_ == candidate_) return false;
      if (candidate_ < 0 || clock_ - candidate_ >= kStateTimeout) {
        candidate_ = clock_;
        return false;
      }
    }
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
  // 발행을 마치고 /clock을 다시 읽은 직후에만 부른다. 500 ms 제한은 연장하지 않는다.
  void limpPublished() {
    if (first_limp_ < 0 || written_ >= 0 || active_) throw std::logic_error("Unexpected initial publication");
    written_ = clock_;
  }
  int64_t initialGap() const { return sample_ - first_limp_; }
  void activate() {
    if (first_limp_ >= 0 && (candidate_ < 0 || sample_ <= candidate_ || sample_ != clock_))
      throw std::logic_error("Expected fresh device feedback");
    active_ = true;
  }
  bool active() const { return active_; }
  double seconds() const { return static_cast<double>(clock_) * 1e-9; }
  int64_t ns() const { return clock_; }

  // 20 ms의 정수 눈금에 맞춘다. 빠진 눈금을 세되 한 표본에 한 번만 실행한다.
  void startPolicy() { next_ = clock_; }
  bool policyDue() { return due(next_, steps, missed); }

  // 일어나기는 걷기와 다른 눈금과 통계를 쓴다. 새 시도에서는 자세 유지 시각도 다시 잰다.
  void startGetUp(double timeout_s, double hold_s) {
    getup_next_ = clock_;
    deadline_ = clock_ + std::llround(timeout_s * 1e9);
    hold_ns_ = std::llround(hold_s * 1e9);
    upright_since_ = -1;
    getup_done = getup_failed = false;
  }
  bool getUpDue() { return !getUpExpired() && due(getup_next_, getup_steps, getup_missed); }
  void getUpResult(bool success, bool upright) {
    if (!success) getup_failed = true;
    if (!upright) upright_since_ = -1;
    else if (upright_since_ < 0) upright_since_ = clock_;
    getup_done = success && upright_since_ >= 0 && clock_ - upright_since_ >= hold_ns_ && clock_ <= deadline_;
  }
  bool getUpExpired() {
    if (clock_ < deadline_ || getup_done) return false;
    // 제한 시각에 걸친 표본에서는 추론하지 않는다. 그 직전까지 남은 눈금만 한 번 센다.
    if (getup_next_ < deadline_) {
      const auto tail = (deadline_ - 1 - getup_next_) / kPeriod + 1;
      getup_missed += tail;
      getup_next_ += tail * kPeriod;
    }
    return true;
  }

  int64_t max_gap = 0;
  uint64_t steps = 0, missed = 0;
  uint64_t getup_steps = 0, getup_missed = 0;
  bool getup_done = false, getup_failed = false;

 private:
  bool due(int64_t& next, uint64_t& executed, uint64_t& skipped) {
    if (clock_ < next) return false;
    const auto skip = (clock_ - next) / kPeriod;
    skipped += skip;
    next += (skip + 1) * kPeriod;
    ++executed;
    return true;
  }
  int64_t getup_next_ = 0, deadline_ = 0, hold_ns_ = 0, upright_since_ = -1;
  [[noreturn]] void timeout(const char* reason, int64_t from, int64_t limit) const {
    throw std::runtime_error(std::string(reason) + ": sim_ns=" + std::to_string(clock_) +
        " previous_ns=" + std::to_string(from) + " gap_ns=" + std::to_string(clock_ - from) +
        " limit_ns=" + std::to_string(limit));
  }
  bool active_ = false;
  int64_t written_ = -1, candidate_ = -1;
  int64_t first_limp_ = -1, clock_ = 0, sample_ = 0, next_ = 0, requested_ = -1, mode_ = -1;
};
