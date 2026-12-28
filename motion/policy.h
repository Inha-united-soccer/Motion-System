#pragma once
#include <array>
#include <functional>
#include <optional>

#include "common/types.h"

// 걷기와 킥을 하는 정책(walk_kick_v3). 정책에 관한 계산은 모두 이 파일 한 쌍에 있다.
// 계산의 순서와 값은 booster_deploy/tasks/walk_kick_all.py와 같아야 한다.

constexpr int kPolicyInputs = 516, kPolicyOutputs = 21;  // 출력: 관절 20 + 걸음 박자 1
constexpr double kPolicyDt = 0.02;                       // 정책은 50 Hz로 돈다
constexpr float kBallMinConfidence = 0.4f;               // 이보다 낮은 공은 받는 쪽(Runner)이 버린다

// 정책을 한 번 돌리는 데 필요한 것.
struct PolicyInputs {
  JointArray q{}, dq{};                // 관절 각도와 속도 (SDK 순서 22개)
  float roll = 0, pitch = 0, yaw = 0;  // 몸통 기울기와 방향 (rad)
  std::array<float, 3> gyro{};         // 몸통 각속도 (rad/s)
  MotionCommand command;               // 무엇을 하라고 할지 (motion/command_source가 고른 것)
  float ball_x = 0, ball_y = 0;        // 마지막으로 받은 공 (로봇 기준 m)
  double ball_age_s = 1e9;             // 그 공을 받은 뒤 지난 시간. 받은 적이 없으면 큰 값
  float head_pitch = 0, head_yaw = 0;  // BT가 준 머리 각도 (rad)
  double head_age_s = 1e9;             // 그 각도를 받은 뒤 지난 시간
  double head_timeout_s = 2.0;         // 이보다 오래된 머리 각도는 쓰지 않는다
};

class Policy {
 public:
  // 정책 모델. 입력 516개를 넣으면 출력 21개를 채운다. 실패하면 false.
  // 실제로는 ONNX 파일(robot/onnx_model)이고, 시험에서는 가짜 모델을 넣는다.
  using Model = std::function<bool(const float* input, float* output)>;
  explicit Policy(Model model);

  // 정책 실행에 들어올 때 부른다. 기억한 것을 모두 지우고, 제자리에 선 상태로 시작한다.
  void start();

  // 20 ms마다 한 번 부른다. 관절 22개의 목표 각도와 kp, kd를 돌려준다.
  // 모델이 실패하거나 숫자가 아닌 값이 나오면 nullopt.
  std::optional<JointCommand> step(const PolicyInputs& in);

  static JointCommand startPose();  // 정책의 기본 자세와 kp, kd (SDK 순서 22개)
  bool kicking() const { return kicking_; }
  bool arrived() const { return arrived_; }

 private:
  static constexpr int kPolicyJoints = 20, kHistory = 10;
  enum class Mode { kNone, kStop, kGo, kKick };  // 직전 step에 하던 것
  struct Pose {
    float x = 0, y = 0, theta = 0;
  };

  bool updateBall(const PolicyInputs& in, float* x, float* y);
  void updateKick(const MotionCommand& command, bool ball, float ball_x, float ball_y);
  Pose walkError(const MotionCommand& command, float yaw);
  void updateArrival(const Pose& error);
  void buildInput(const PolicyInputs& in, float frequency, float phase, const Pose& error, float ball_x, float ball_y);

  Model model_;
  std::array<float, kPolicyInputs> input_{};
  std::array<float, kPolicyOutputs> output_{};

  // 최근 10프레임. 오래된 것이 앞, 지금 것이 맨 뒤이다.
  bool has_history_ = false;
  std::array<std::array<float, 3>, kHistory> gravity_{}, gyro_{};
  std::array<std::array<float, kPolicyJoints>, kHistory> joint_{}, action_{};
  std::array<float, kHistory> kick_{};
  std::array<std::array<float, 2>, kHistory> ball_{};

  std::array<float, kPolicyJoints> last_action_{};  // 직전에 정책이 낸 관절 출력
  float gait_action_ = 0;                     // 직전에 정책이 낸 박자 출력
  float gait_process_ = 0;                    // 걸음 위상 0~1

  // 목표. 좌표는 "world"이지만 실제 로봇은 위치를 모르므로 로봇은 항상 (0, 0)에 있고 방향(yaw)만 실제 값이다.
  Mode mode_ = Mode::kNone;
  Pose goal_, filtered_goal_;
  bool arrived_ = true, new_goal_ = true;
  float outside_s_ = 0;    // 도착한 뒤 목표에서 벗어나 있던 시간
  float follow_left_ = 0;  // 정지한 뒤 목표가 로봇을 따라가는 남은 시간

  // 공 기억
  bool have_ball_ = false;
  float ball_x_ = 0, ball_y_ = 0, ball_yaw_ = 0;
  double ball_unseen_s_ = 0;

  // 킥
  bool kicking_ = false;
  bool kick_allowed_ = true;   // false이면 킥 신호가 꺼졌다 켜질 때까지 다시 차지 않는다
  bool ball_was_near_ = false;
};
