#include "motion/policy.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "robot/joints.h"

namespace {

// ---------------------------------------------------------------------------------------------
// 학습과 같아야 하는 값. 정책을 새로 학습하면 여기를 같이 본다. 괄호는 walk_kick_all.py의 이름이다.
// 22개짜리는 SDK 순서(머리 2, 왼팔 4, 오른팔 4, 왼다리 6, 오른다리 6)이다.
// ---------------------------------------------------------------------------------------------
const JointArray kDefaultPose = {0.f, 0.f,                                  // (K1_22DOF_DEFAULT_JOINT_POS)
                                 0.f,   -1.4f, 0.f, -0.4f, 0.f,   1.4f, 0.f, 0.4f,
                                 -0.2f, 0.f,   0.f, 0.4f,  -0.2f, 0.f,
                                 -0.2f, 0.f,   0.f, 0.4f,  -0.2f, 0.f};
const JointArray kKp = {4, 4, 10, 10, 10, 10, 10, 10, 10, 10,               // (K1_22DOF_STIFFNESS)
                        80, 80, 80, 80, 50, 50, 80, 80, 80, 80, 50, 50};
const JointArray kKd = {1, 1, 1, 1, 1, 1, 1, 1, 1, 1,                       // (K1_22DOF_DAMPING)
                        4, 4, 4, 4, 2, 2, 4, 4, 4, 4, 2, 2};
constexpr int kFirstPolicyJoint = 2;       // 정책 관절 i번 = SDK 관절 i+2번. 머리 2개는 정책이 움직이지 않는다
constexpr float kActionClip = 2.0f;        // 정책 출력을 ±2로 자른다 (clip_actions)
constexpr float kTargetLimit = 0.9f;       // 관절 목표는 범위의 90% 안 (JOINT_TARGET_LIMIT_FACTOR)
constexpr float kGaitFrequency = 1.5f;     // 걸음 박자 Hz (gait_frequency)
constexpr float kGaitMaxOffset = 0.5f;     // 정책이 바꿀 수 있는 폭 (gait_frequency_max_offset)
constexpr float kGoalFilterTime = 0.2f;    // 목표를 부드럽게 따르는 시간 (goal_filter_time)
constexpr float kGoalJump = 0.5f;          // 목표가 이보다 많이 바뀌면 바로 따른다 (goal_jump_distance)
constexpr float kArriveDistance = 0.05f, kArriveAngle = 0.12f;  // 도착 (arrival_enter)
constexpr float kLeaveDistance = 0.15f, kLeaveAngle = 0.25f;    // 다시 걷기 (arrival_exit)
constexpr float kLeaveDelay = 0.3f;        // 이만큼 벗어나 있어야 다시 걷는다 (arrival_exit_delay)
constexpr float kStopFollow = 1.25f;       // 0 0 0 뒤 목표가 로봇을 따라가는 시간 (stop_follow_s)
constexpr float kInputLimit = 3.0f;        // 목표와 공 입력의 거리 상한 m (input_distance_limit, ball_input_limit)
constexpr float kKickBehind = 0.5f;        // 킥 목표: 공에서 찰 방향 반대로 이만큼 (kick_goal_behind)
constexpr float kKickNear = 0.6f, kKickGone = 1.2f;  // 공이 near 안에 왔다가 gone보다 멀어지면 찬 것이다
constexpr double kBallSeen = 0.3;          // 받은 지 이만큼까지는 본 것으로 친다 (ball_timeout_s)
constexpr double kBallHold = 0.5;          // 그 뒤 이만큼은 기억한 값을 쓴다 (ball_hold_s)
constexpr float kHeadHeight = 0.55f;       // 머리가 공을 볼 때 쓰는 머리 높이 m (head_track_height_m)
constexpr float kNoBallX = 1.5f, kNoBallY = 0.f;  // 공을 본 적이 없을 때 보는 곳 (missing_ball_rel_xy)
constexpr float kZero = 0.001f;            // x, y, theta가 모두 이보다 작으면 0 0 0으로 본다
const float kDt = static_cast<float>(kPolicyDt);

// 입력 516개에서 각 묶음이 시작하는 자리 (PolicyInput.build)
enum { kGait = 0, kGravity = 3, kGyro = 33, kJoint = 63, kVelocity = 263, kAction = 283, kGoal = 483, kKick = 486, kBall = 496 };

float wrapToPi(float angle) { return std::remainder(angle, 2.f * static_cast<float>(M_PI)); }

// 방향은 그대로 두고 거리만 limit 이하로 줄인다. (limit_distance)
void limitDistance(float* x, float* y, float limit) {
  const float scale = std::min(limit / std::max(std::hypot(*x, *y), 1e-6f), 1.f);
  *x *= scale;
  *y *= scale;
}

// 한 칸씩 앞으로 밀고 맨 뒤에 새 프레임을 넣는다. 처음이면 10칸을 모두 채운다.
template <typename Frames, typename Frame>
void push(Frames* frames, const Frame& frame, bool first) {
  if (first) {
    frames->fill(frame);
  } else {
    std::rotate(frames->begin(), frames->begin() + 1, frames->end());
    frames->back() = frame;
  }
}

}  // namespace

Policy::Policy(Model model) : model_(std::move(model)) { start(); }

JointCommand Policy::startPose() {
  JointCommand pose;
  pose.q = kDefaultPose;
  pose.kp = kKp;
  pose.kd = kKd;
  return pose;
}

// Python의 reset()과 같다. 도착한 상태, 새 목표 상태로 시작하므로 start() 뒤 첫 명령은 바로 따른다.
void Policy::start() {
  has_history_ = false;
  last_action_.fill(0.f);
  gait_action_ = gait_process_ = 0.f;
  mode_ = Mode::kNone;
  goal_ = filtered_goal_ = Pose{};
  arrived_ = new_goal_ = true;
  outside_s_ = follow_left_ = 0.f;
  have_ball_ = false;
  ball_unseen_s_ = 0;
  kicking_ = false;
  kick_allowed_ = true;
  ball_was_near_ = false;
}

std::optional<JointCommand> Policy::step(const PolicyInputs& in) {
  // 1. 공: 이번 step에 쓸 공의 위치. 없을 수도 있다.
  float ball_x = 0, ball_y = 0;
  const bool ball = updateBall(in, &ball_x, &ball_y);

  // 2. 킥을 시작하거나 끝낸다.
  updateKick(in.command, ball, ball_x, ball_y);

  // 3. 정책에 넣을 목표 오차 (로봇 기준)
  Pose error;
  float ball_in_x = 0, ball_in_y = 0;
  if (kicking_) {
    // 공에서 찰 방향의 반대로 kKickBehind 떨어진 곳이 목표이다. 킥 중에는 도착하지 않는다. (kick_goal_error)
    const float theta = wrapToPi(in.command.kick_theta);  // 정책이 배운 범위(-π~π)로 맞춘다
    error = {ball_x - kKickBehind * std::cos(theta), ball_y - kKickBehind * std::sin(theta), theta};
    limitDistance(&error.x, &error.y, kInputLimit);
    ball_in_x = ball_x;
    ball_in_y = ball_y;
    limitDistance(&ball_in_x, &ball_in_y, kInputLimit);
    arrived_ = false;
    outside_s_ = 0.f;
    new_goal_ = true;
    mode_ = Mode::kKick;
  } else {
    error = walkError(in.command, in.yaw);
  }

  // 4. 걸음 박자: 직전에 정책이 낸 박자 출력으로 위상을 나아가게 한다. 도착하면 둘 다 0이다. (GaitClock)
  float frequency = 0.f;
  if (arrived_) {
    gait_process_ = 0.f;
  } else {
    frequency = kGaitFrequency + std::clamp(gait_action_, -kGaitMaxOffset, kGaitMaxOffset);
    gait_process_ = std::fmod(gait_process_ + kDt * frequency, 1.f);
  }

  // 5. 입력 516개를 만들어 모델에 넣는다.
  buildInput(in, frequency, gait_process_, error, ball_in_x, ball_in_y);
  const auto finite = [](float v) { return std::isfinite(v); };
  if (!std::all_of(input_.begin(), input_.end(), finite)) return std::nullopt;
  if (!model_(input_.data(), output_.data())) return std::nullopt;
  if (!std::all_of(output_.begin(), output_.end(), finite)) return std::nullopt;

  // 6. 출력을 ±2로 자른다. 앞 20개는 관절, 21번째는 걸음 박자이다. 다음 step의 입력에도 자른 값을 넣는다.
  for (float& value : output_) value = std::clamp(value, -kActionClip, kActionClip);
  std::copy(output_.begin(), output_.begin() + kPolicyJoints, last_action_.begin());
  gait_action_ = output_[kPolicyJoints];

  // 7. 관절 목표 = 기본 자세 + 출력. 범위의 90% 안으로 자른다. (clip_joint_targets)
  JointCommand command = startPose();
  for (int i = 0; i < kPolicyJoints; ++i) {
    const int joint = i + kFirstPolicyJoint;
    const float mid = 0.5f * (kJoints[joint].min + kJoints[joint].max);
    const float half = 0.5f * (kJoints[joint].max - kJoints[joint].min) * kTargetLimit;
    command.q[joint] = std::clamp(kDefaultPose[joint] + last_action_[i], mid - half, mid + half);
  }

  // 머리는 정책이 움직이지 않는다. BT가 준 각도 → 마지막으로 받은 공 → 앞 1.5 m 순서로 본다. (_apply_internal_head_targets)
  float head_yaw, head_pitch;
  if (in.head_age_s <= in.head_timeout_s && std::isfinite(in.head_yaw) && std::isfinite(in.head_pitch)) {
    head_yaw = in.head_yaw;
    head_pitch = in.head_pitch;
  } else {
    const bool received = in.ball_age_s < 1e8 && std::isfinite(in.ball_x) && std::isfinite(in.ball_y);
    const float x = received ? in.ball_x : kNoBallX, y = received ? in.ball_y : kNoBallY;
    head_yaw = std::atan2(y, x);
    head_pitch = std::atan2(kHeadHeight, std::max(0.05f, std::hypot(x, y)));
  }
  command.q[0] = std::clamp(head_yaw, kJoints[0].min, kJoints[0].max);
  command.q[1] = std::clamp(head_pitch, kJoints[1].min, kJoints[1].max);
  return command;
}

// 받은 지 kBallSeen까지는 본 것이다. 그 뒤 kBallHold 동안은 마지막 좌표를 몸이 돈 만큼 돌려서 쓴다.
// 공이 발 가까이 오면 카메라에서 잠깐 사라질 수 있기 때문이다. (ball_timeout_s, BallMemory)
bool Policy::updateBall(const PolicyInputs& in, float* x, float* y) {
  if (in.ball_age_s <= kBallSeen && std::isfinite(in.ball_x) && std::isfinite(in.ball_y)) {
    have_ball_ = true;
    ball_x_ = in.ball_x;
    ball_y_ = in.ball_y;
    ball_yaw_ = in.yaw;
    ball_unseen_s_ = 0;
    *x = ball_x_;
    *y = ball_y_;
    return true;
  }
  ball_unseen_s_ += kPolicyDt;
  if (!have_ball_ || ball_unseen_s_ > kBallHold + 1e-6) return false;
  const float turn = ball_yaw_ - in.yaw;  // 몸이 왼쪽으로 돌면 공은 그만큼 오른쪽으로 간다
  *x = std::cos(turn) * ball_x_ - std::sin(turn) * ball_y_;
  *y = std::sin(turn) * ball_x_ + std::cos(turn) * ball_y_;
  return true;
}

// 킥 신호가 있고 공이 있으면 찬다.
//   조이스틱(kick_once): 한 번 차거나 공을 놓치면 끝내고, 킥 신호가 꺼졌다 켜져야 다시 찬다.
//   토픽: 킥 신호가 켜져 있는 동안 계속 찬다. 찬 뒤에도 멀어진 공을 다시 쫓아간다.
void Policy::updateKick(const MotionCommand& command, bool ball, float ball_x, float ball_y) {
  if (!command.kick) {
    kicking_ = false;
    kick_allowed_ = true;
    return;
  }
  if (!command.kick_once) kick_allowed_ = true;  // 토픽의 킥은 "다시 눌러야 함"에 묶이지 않는다
  if (!kicking_ && kick_allowed_ && ball) {
    kicking_ = true;
    ball_was_near_ = false;
  }
  if (!kicking_) return;

  bool end = false;
  if (!ball) {
    end = true;  // 공을 놓쳤다
  } else {
    // 공이 가까이 있다가 멀어지면 찬 것이다. 위치를 몰라도 킥이 끝났는지 아는 방법이다. (KickWatch)
    const float distance = std::hypot(ball_x, ball_y);
    ball_was_near_ |= distance < kKickNear;
    if (ball_was_near_ && distance > kKickGone) {
      if (command.kick_once) {
        end = true;
      } else {
        ball_was_near_ = false;  // 끝내지 않고 다시 쫓아간다
      }
    }
  }
  if (end) {
    kicking_ = false;
    if (command.kick_once) kick_allowed_ = false;
  }
}

// 걷기와 정지의 목표 오차. 목표 → 필터 → 로봇 기준 오차 → 도착 판단 순서이다. (_command의 걷기 부분)
// 실제 로봇은 위치를 모르므로 로봇은 항상 (0, 0)에 있다고 본다. 목표가 매 step 다시 들어오므로 그래도 된다.
Policy::Pose Policy::walkError(const MotionCommand& command, float yaw) {
  const Pose pose{0.f, 0.f, yaw};
  const bool zero = std::fabs(command.x) < kZero && std::fabs(command.y) < kZero && std::fabs(command.theta) < kZero;
  if (zero) {
    // 0 0 0: 지금 자리를 목표로 하고, kStopFollow 동안 목표가 로봇을 따라간다. (_stop)
    if (mode_ != Mode::kStop) {
      goal_ = pose;
      follow_left_ = kStopFollow;
      new_goal_ = true;
    }
    mode_ = Mode::kStop;
  } else {
    // 로봇 기준 목표를 지금 방향만큼 돌려서 둔다. 서 있다가 또는 킥을 하다가 받은 목표는 새 목표이다.
    goal_ = {std::cos(yaw) * command.x - std::sin(yaw) * command.y, std::sin(yaw) * command.x + std::cos(yaw) * command.y,
             wrapToPi(yaw + command.theta)};
    follow_left_ = 0.f;
    if (mode_ != Mode::kGo) new_goal_ = true;
    mode_ = Mode::kGo;
  }
  const bool following = follow_left_ > 0.f;
  if (following) {
    goal_ = pose;
    new_goal_ = true;
  }

  // 흔들리는 목표는 부드럽게, 새 목표나 많이 바뀐 목표는 바로 따른다. (_filter_goal)
  Pose change{goal_.x - filtered_goal_.x, goal_.y - filtered_goal_.y, wrapToPi(goal_.theta - filtered_goal_.theta)};
  if (new_goal_ || std::hypot(change.x, change.y) > kGoalJump) {
    filtered_goal_ = goal_;
  } else {
    const float gain = kDt / (kGoalFilterTime + kDt);
    filtered_goal_ = {filtered_goal_.x + change.x * gain, filtered_goal_.y + change.y * gain,
                      wrapToPi(filtered_goal_.theta + change.theta * gain)};
  }

  const float dx = filtered_goal_.x - pose.x, dy = filtered_goal_.y - pose.y;
  Pose error{std::cos(yaw) * dx + std::sin(yaw) * dy, -std::sin(yaw) * dx + std::cos(yaw) * dy,
             wrapToPi(filtered_goal_.theta - pose.theta)};
  if (following) error = Pose{};
  updateArrival(error);
  new_goal_ = false;
  follow_left_ = std::max(follow_left_ - kDt, 0.f);
  if (arrived_) return Pose{};
  limitDistance(&error.x, &error.y, kInputLimit);
  return error;
}

// 5 cm, 0.12 rad 안이면 도착이다. 도착한 뒤에는 확실히 벗어났을 때만 다시 걷는다. (_update_arrival)
void Policy::updateArrival(const Pose& error) {
  const float distance = std::hypot(error.x, error.y), heading = std::fabs(error.theta);
  if (new_goal_ || !arrived_) {
    arrived_ = distance < kArriveDistance && heading < kArriveAngle;
    outside_s_ = 0.f;
    return;
  }
  const bool outside = distance > kLeaveDistance || heading > kLeaveAngle;
  outside_s_ = outside ? outside_s_ + kDt : 0.f;
  if (outside_s_ >= kLeaveDelay - 1e-6f) {
    arrived_ = false;
    outside_s_ = 0.f;
  }
}

// 센서 값과 명령을 정책 입력 516개로 늘어놓는다. (PolicyInput.build)
void Policy::buildInput(const PolicyInputs& in, float frequency, float phase, const Pose& error, float ball_x,
                        float ball_y) {
  // 몸통에서 본 중력 방향. 똑바로 서 있으면 (0, 0, -1)이다.
  const std::array<float, 3> gravity = {std::sin(in.pitch), -std::cos(in.pitch) * std::sin(in.roll),
                                        -std::cos(in.pitch) * std::cos(in.roll)};
  std::array<float, kPolicyJoints> joint{};
  for (int i = 0; i < kPolicyJoints; ++i) joint[i] = in.q[i + kFirstPolicyJoint] - kDefaultPose[i + kFirstPolicyJoint];

  // 킥 신호가 없으면 공은 0, 0으로 넣는다.
  const bool first = !has_history_;
  push(&gravity_, gravity, first);
  push(&gyro_, in.gyro, first);
  push(&joint_, joint, first);
  push(&action_, last_action_, first);
  push(&kick_, kicking_ ? 1.f : 0.f, first);
  push(&ball_, kicking_ ? std::array<float, 2>{ball_x, ball_y} : std::array<float, 2>{0.f, 0.f}, first);
  has_history_ = true;

  const float angle = 2.f * static_cast<float>(M_PI) * phase;
  input_[kGait] = frequency;
  input_[kGait + 1] = std::cos(angle);
  input_[kGait + 2] = std::sin(angle);
  for (int k = 0; k < kHistory; ++k) {
    std::copy(gravity_[k].begin(), gravity_[k].end(), input_.begin() + kGravity + 3 * k);
    std::copy(gyro_[k].begin(), gyro_[k].end(), input_.begin() + kGyro + 3 * k);
    std::copy(joint_[k].begin(), joint_[k].end(), input_.begin() + kJoint + kPolicyJoints * k);
    std::copy(action_[k].begin(), action_[k].end(), input_.begin() + kAction + kPolicyJoints * k);
    input_[kKick + k] = kick_[k];
    std::copy(ball_[k].begin(), ball_[k].end(), input_.begin() + kBall + 2 * k);
  }
  for (int i = 0; i < kPolicyJoints; ++i) input_[kVelocity + i] = in.dq[i + kFirstPolicyJoint];  // 관절 속도는 지금 값만
  input_[kGoal] = error.x;
  input_[kGoal + 1] = error.y;
  input_[kGoal + 2] = error.theta;
}
