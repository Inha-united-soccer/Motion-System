#include "ros/recovery_report.h"
#include "check.h"

int main() {
  using State = MotionState;
  RecoveryReport report;
  report.transition(State::kFallen, State::kGetUp);
  for (int i = 0; i < 806; ++i) report.transition(State::kGetUp, State::kGetUp);
  CHECK(report.attempts == 1 && report.failed == 0 && report.completed == 0);

  report.transition(State::kGetUp, State::kFall);
  report.transition(State::kFall, State::kFall);
  CHECK(report.attempts == 1 && report.failed == 1 && report.completed == 0);

  report.transition(State::kFall, State::kFallen);
  report.transition(State::kFallen, State::kGetUp);
  report.transition(State::kGetUp, State::kPolicy);
  report.transition(State::kPolicy, State::kPolicy);
  CHECK(report.attempts == 2 && report.failed == 1 && report.completed == 1);

  // 비상 중단과 정책 미준비에 따른 힘 없음은 성공·실패로 집계하지 않는다.
  for (State exit : {State::kEmergency, State::kLimp}) {
    RecoveryReport interrupted;
    interrupted.transition(State::kFallen, State::kGetUp);
    interrupted.transition(State::kGetUp, exit);
    CHECK(interrupted.attempts == 1 && interrupted.failed == 0 && interrupted.completed == 0);
  }
}
