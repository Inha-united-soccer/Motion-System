#pragma once

#include <cstdint>
#include <string>

#include "motion/motion_state.h"

// 상태를 기록하기만 한다. 모션과 상태 기계는 이 값을 입력으로 사용하지 않는다.
struct RecoveryReport {
  void transition(MotionState previous, MotionState state) {
    if (previous == state) return;
    if (state == MotionState::kGetUp) ++attempts;
    if (previous == MotionState::kGetUp && state == MotionState::kFall) ++failed;
    if (previous == MotionState::kGetUp && state == MotionState::kPolicy) ++completed;
  }

  std::string encode(MotionState state, bool ready, int64_t now, bool active, bool auto_getup) const {
    const char* name = "emergency";
    switch (state) {
      case MotionState::kEmergency: break;
      case MotionState::kLimp: name = "limp"; break;
      case MotionState::kPrepare: name = "prepare"; break;
      case MotionState::kPolicy: name = "policy"; break;
      case MotionState::kFall: name = "fall"; break;
      case MotionState::kFallen: name = "fallen"; break;
      case MotionState::kGetUp: name = "getup"; break;
    }
    return std::string(R"({"state":")") + name + R"(","phase":")" + (active ? name : "pre_custom")
        + R"(","auto_getup":)" + (auto_getup ? "true" : "false") + R"(,"attempts":)" + std::to_string(attempts)
        + R"(,"failed":)" + std::to_string(failed) + R"(,"completed":)" + std::to_string(completed)
        + R"(,"ready":)" + (ready ? "true" : "false") + R"(,"stamp_ns":)" + std::to_string(now) + "}";
  }

  uint64_t attempts = 0, failed = 0, completed = 0;
};
