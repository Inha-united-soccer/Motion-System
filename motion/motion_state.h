#pragma once
#include "common/types.h"
#include "motion/fall.h"
#include "motion/hold_detector.h"

enum class MotionState { kEmergency, kLimp, kPrepare, kPolicy, kFall };  // 비상, 힘 없음, 준비 자세, 정책 실행, 넘어짐

// 상태를 정할 때 보는 것.
struct Sensors {
  RobotMode mode = RobotMode::kUnknown;
  bool low_state_ok = false;    // 관절 상태가 제때 들어오고 있는지
  bool fresh = true;            // 이번에 새 관절 상태를 받았다. 아니면 아래 기울기는 예전 값이다
  bool prepare_ready = false;   // 준비 자세 값을 읽어 두었는지. 아니면 STAND를 무시한다
  bool policy_ready = false;    // 정책 파일을 읽어 두었는지. 아니면 WALK를 무시한다
  bool policy_failed = false;   // 정책 계산이 실패했다 (숫자가 아닌 값)
  float roll = 0, pitch = 0;    // rad
  std::array<float, 3> gyro{};  // rad/s
};

struct StateSettings {
  double hold_s = 2.0;                                  // STAND·WALK를 누르고 있어야 하는 시간
  float upright_rad = 0.2618f, upright_gyro = 0.2618f;  // WALK가 허락되는 기울기와 각속도 (15°, 15°/s)
  float fall_angle_rad = 0.7854f;                       // 정책 실행 중 이보다 기울면 넘어진 것이다 (45°)
  double fall_confirm_s = 0.02;                         // 이 시간 동안 계속 넘어야 한다
  double fall_hold_s = 2.0;                             // 넘어짐 상태에 머무는 시간. 그 뒤 힘 없음이 된다
};

// 버튼과 로봇 모드, 기울기를 보고 지금 상태를 정한다.
//   비상 → 힘 없음          로봇이 CUSTOM 모드가 되면
//   힘 없음 → 준비 자세     STAND를 hold_s 동안 누르면
//   준비 자세 → 정책 실행   WALK를 hold_s 동안 누르고, 똑바로 서 있고, 정책 파일을 읽어 두었으면
//   정책 실행 → 준비 자세   STAND를 누르는 순간 (누름 신호를 놓쳐도 "길게 누르는 중" 신호로 멈춘다)
//   정책 실행 → 넘어짐      기울기가 fall_angle을 넘으면. fall_hold_s 뒤에 힘 없음이 된다
//   정책 실행 → 힘 없음     정책 계산이 실패하면
//   어디서든 → 비상         F1을 누르거나, CUSTOM에서 나가거나, 관절 상태가 끊기면
class MotionStateMachine {
 public:
  explicit MotionStateMachine(const StateSettings& settings);
  void onButton(Button button, ButtonEvent event, double now);
  MotionState update(const Sensors& sensors, double now);
  MotionState state() const { return state_; }

 private:
  void set(MotionState state);

  StateSettings settings_;
  MotionState state_ = MotionState::kEmergency;
  bool wait_mode_change_ = true;  // CUSTOM이 아닌 모드를 한 번 볼 때까지 비상에 머문다 (처음 켰을 때, F1을 눌렀을 때)
  HoldDetector stand_, walk_;
  FallDetector fall_;
  double fall_since_ = 0;  // 넘어짐 상태가 된 시각
};
