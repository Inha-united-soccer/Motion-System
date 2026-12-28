#include "guard/guard_logic.h"

namespace {
constexpr double kEnterTimeout = 3.0;  // 이 시간 안에 CUSTOM이 안 되면 포기하고 DAMP로 돌아간다
}

/*
                 F1 길게                  CUSTOM 확인
  kEmergency ──────────────→ kEntering ──────────────→ kRunning
      ↑  ↑                       │                        │
      │  └───── 3초 초과 ───────-─┘                        │
      │ F1 뗌                                             │
  kEmergencyPressed ←──── F1 누름 (어디서든) ─────────────---┘
*/

void GuardLogic::onF1(ButtonEvent event, double now) {
  // DAMP가 이미 확인됐는데 또 눌렸다면, 그 사이의 "뗐다"는 신호를 놓친 것이다.
  const bool released = event == ButtonEvent::kPressUp || (event == ButtonEvent::kPressDown && !damping_pending_);
  if (released && state_ == State::kEmergencyPressed) state_ = State::kEmergency;

  const bool in_damping = state_ == State::kEmergency && mode_ == RobotMode::kDamping && !damping_pending_;
  if (event == ButtonEvent::kPressDown && !in_damping) {
    state_ = State::kEmergencyPressed;
    damping_pending_ = true;
  } else if (event == ButtonEvent::kLongPressStart && in_damping) {
    state_ = State::kEntering;
    entering_since_ = now;
  }
}

void GuardLogic::onMode(RobotMode mode, double now) {
  // 비상인데 로봇이 CUSTOM이면 DAMP로 바꾼다. CUSTOM으로 바뀌는 도중에 F1을 눌러 늦게 CUSTOM이 된 경우,
  // 이 프로그램이 죽었다가 다시 켜진 경우, 다른 프로그램이 CUSTOM으로 바꾼 경우이다.
  const bool emergency = state_ == State::kEmergency || state_ == State::kEmergencyPressed;
  if (emergency && mode == RobotMode::kCustom) damping_pending_ = true;
  if (mode != RobotMode::kUnknown) mode_ = mode;
  if (mode == RobotMode::kDamping) damping_pending_ = false;

  if (state_ == State::kEntering) {
    if (mode == RobotMode::kCustom) {
      state_ = State::kRunning;
    } else if (now - entering_since_ > kEnterTimeout) {
      state_ = State::kEmergency;
      damping_pending_ = true;  // 늦게 CUSTOM으로 바뀌는 것을 막는다
    }
  } else if (state_ == State::kRunning && mode == RobotMode::kDamping) {
    state_ = State::kEmergency;  // 리모컨 등 다른 곳에서 DAMP로 바꿨다
  }
}

RobotMode GuardLogic::request() const {
  if (damping_pending_) return RobotMode::kDamping;
  return state_ == State::kEntering ? RobotMode::kCustom : RobotMode::kUnknown;
}
