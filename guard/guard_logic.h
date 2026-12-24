#pragma once
#include "common/types.h"

// F1과 실제 로봇 모드를 보고, DAMP나 CUSTOM 중 무엇을 요청할지 정한다.
//   F1을 누르는 순간    → DAMP가 될 때까지 계속 요청 (비상)
//   DAMP에서 F1 길게    → CUSTOM 요청. 비상을 건 F1은 뗀 뒤에 다시 눌러야 한다.
class GuardLogic {
 public:
  enum class State {
    kEmergencyPressed,  // 비상을 건 F1을 아직 떼지 않음
    kEmergency,         // 비상. F1 길게를 기다림
    kEntering,          // CUSTOM으로 바꾸는 중
    kRunning,           // CUSTOM에서 모션 프로그램이 움직임
  };

  void onF1(ButtonEvent event, double now);
  void onMode(RobotMode mode, double now);  // 로봇에서 읽은 실제 모드. 못 읽었으면 kUnknown
  RobotMode request() const;                // 지금 요청할 모드. 없으면 kUnknown
  State state() const { return state_; }

 private:
  State state_ = State::kEmergency;
  RobotMode mode_ = RobotMode::kUnknown;  // 마지막으로 읽은 모드
  bool damping_pending_ = false;          // DAMP가 확인될 때까지 계속 요청
  double entering_since_ = 0;
};
