#pragma once
#include "common/types.h"
#include "motion/fall.h"
#include "motion/hold_detector.h"

// 비상, 힘 없음, 준비 자세, 정책 실행, 넘어짐(힘을 빼고 머리를 보호하는 2초), 넘어져 누움(신호를 기다림), 일어나기
enum class MotionState { kEmergency, kLimp, kPrepare, kPolicy, kFall, kFallen, kGetUp };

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
  // 넘어진 뒤 일어나기
  bool getup_ready = false;    // 일어나기 정책 파일을 읽어 두었다. 아니면 신호가 와도 시작하지 않는다
  bool getup_allowed = false;  // BT의 허락 (goal의 angular.x, 지금 값)
  bool getup_pressed = false;  // 조이스틱 rb를 누른 순간
  bool getup_done = false;     // 이번 시도에서 다 일어나 안정됐다 (motion/getup)
  bool getup_failed = false;   // 이번 시도가 실패했다
};

struct StateSettings {
  double hold_s = 2.0;                                  // STAND·WALK를 누르고 있어야 하는 시간
  float upright_rad = 0.2618f, upright_gyro = 0.2618f;  // WALK가 허락되는 기울기와 각속도 (15°, 15°/s)
  float fall_angle_rad = 0.7854f;                       // 정책 실행 중 이보다 기울면 넘어진 것이다 (45°)
  double fall_confirm_s = 0.02;                         // 이 시간 동안 계속 넘어야 한다
  double fall_hold_s = 2.0;                             // 넘어짐 상태에 머무는 시간. 그 뒤 넘어져 누움이 된다
  float getup_still_gyro = 0.2618f;                     // 각속도 세 축이 이보다 작아야 "멈춰 있다"고 본다 (15°/s)
  double getup_still_s = 0.5;                           // 누워서 멈춘 것이 이만큼 이어져야 일어나기를 시작한다
  int getup_max_tries = 3;                              // 이만큼 시도해도 못 일어나면 힘 없음으로 간다
  double fallen_upright_s = 1.0;                        // 넘어져 누운 뒤 몸이 이만큼 서 있으면 힘 없음으로 간다
};

// 버튼과 로봇 모드, 기울기를 보고 지금 상태를 정한다.
//   비상 → 힘 없음          로봇이 CUSTOM 모드가 되면
//   힘 없음 → 준비 자세     STAND를 hold_s 동안 누르면. 누워 있으면(기울기가 fall_angle 밖) 듣지 않는다
//   준비 자세 → 정책 실행   WALK를 hold_s 동안 누르고, 똑바로 서 있고, 정책 파일을 읽어 두었으면
//   정책 실행 → 준비 자세   STAND를 누르는 순간 (누름 신호를 놓쳐도 "길게 누르는 중" 신호로 멈춘다)
//   정책 실행, 준비 자세 → 넘어짐   기울기가 fall_angle을 넘으면
//   넘어짐 → 넘어져 누움    fall_hold_s가 지나면
//   넘어져 누움 → 일어나기  누워서(기울기가 fall_angle 밖) 멈춘 것이 getup_still_s 동안 이어졌고, 일어나기 정책 파일이 있고,
//                           "일어나도 된다" 신호(BT의 허락, 또는 누워 있는 동안 조이스틱 rb를 누른 적이 있음)가 있으면
//   넘어져 누움 → 힘 없음   몸이 fallen_upright_s 동안 서 있으면(사람이 일으켜 세움), 또는 getup_max_tries번 실패했으면
//   일어나기 → 정책 실행    다 일어나 안정되면. 준비 자세를 거치지 않는다 (걷기 정책 파일이 없으면 힘 없음)
//   일어나기 → 넘어짐       실패하면. 힘을 빼고 fall_hold_s 뒤 다시 넘어져 누움이 된다
// 일어나기와 걷기를 엮는 규칙은 모두 여기에 있다. 일어나기 신호는 넘어져 누운 상태에서만 듣고, 시작할지 정하는
// 순간에만 본다. 시작한 뒤에는 신호가 꺼져도 끝까지 한다. 넘어진 동안과 일어나는 동안에는 STAND와 WALK를 듣지 않는다.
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
  double fall_since_ = 0;      // 넘어짐 상태가 된 시각
  double upright_since_ = -1;  // 넘어져 누운 상태에서 몸이 서 있기 시작한 시각. 누워 있으면 -1
  double still_since_ = -1;    // 넘어져 누운 상태에서 누워서 멈춰 있기 시작한 시각. 움직이거나 서 있으면 -1
  bool getup_pressed_ = false; // 넘어져 누운 동안 조이스틱 rb를 누른 적이 있다. 이 상태에서 나가면 잊는다
  int getup_tries_ = 0;        // 이번에 넘어진 뒤 일어나기를 시도한 횟수. 성공하거나 힘 없음·비상이 되면 0
};
