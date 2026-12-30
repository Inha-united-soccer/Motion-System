#include "ros/simulation.h"
#include "ros/clock_stamp.h"
#include "motion/limp.h"
#include "robot/input_validation.h"
#include "robot/goal_message.h"

#include <algorithm>
#include <cstdlib>
#include <stdexcept>

namespace {
using motion_input::narrow;

bool flag(const char* key) {
  const char* value = std::getenv(key);
  if (!value || std::string(value) == "0") return false;
  if (std::string(value) == "1") return true;
  throw std::runtime_error(std::string(key) + " must be 0 or 1");
}

std::optional<JointState> decode(const booster_interface::msg::LowState& sample) {
  if (sample.motor_state_serial.size() != kJointCount) return std::nullopt;
  JointState s;
  for (size_t i = 0; i < kJointCount; ++i) {
    s.q[i] = sample.motor_state_serial[i].q;
    s.dq[i] = sample.motor_state_serial[i].dq;
  }
  s.roll = sample.imu_state.rpy[0];
  s.pitch = sample.imu_state.rpy[1];
  s.yaw = sample.imu_state.rpy[2];
  s.gyro = sample.imu_state.gyro;
  if (!motion_input::validState(s)) return std::nullopt;
  return s;
}
}  // namespace

Simulation::Simulation(const Config& config, const TopicNames& names)
    : Node("studio_motion", rclcpp::NodeOptions().enable_rosout(false)), runner_(config) {
  if (!get_parameter("use_sim_time").as_bool()) throw std::runtime_error("Studio motion requires use_sim_time");
  rcl_interfaces::msg::ParameterDescriptor startup_only;
  startup_only.read_only = true;
  if (!flag("INHA_STUDIO_OPERATOR_BUTTON"))
    throw std::runtime_error("Studio operator_button v1 required (INHA_STUDIO_OPERATOR_BUTTON=1)");
  auto_getup_ = declare_parameter<bool>("studio_auto_getup", flag("INHA_STUDIO_AUTO_GETUP"), startup_only);
  RCLCPP_INFO(get_logger(), "studio_auto_getup=%s", auto_getup_ ? "true" : "false");
  rpc_ = create_client<Rpc>("/booster_rpc_service");
  commands_ = create_publisher<LowCmd>("/joint_ctrl", 1);
  ready_pub_ = create_publisher<Ready>("/studio/motion_ready", 1);
  recovery_pub_ = create_publisher<Recovery>("/studio/recovery_state", rclcpp::QoS(16).reliable());
  buttons_ = create_subscription<OperatorButton>("/studio/operator_button", 16,
      [this](const OperatorButton& input) {
        const auto t = stamp();
        if (t && active_) operator_input_.receive(runner_.machine_, input.data, *t);
      });
  // 실물 Guard와 같이 실제로 관절 토픽에서 관찰한 명령만 진입 판단에 쓴다.
  observed_commands_ = create_subscription<LowCmd>("/joint_ctrl", 16, [this](const LowCmd& cmd) {
    const auto t = stamp();
    if (!t) return;
    const auto& motors = cmd.motor_cmd;
    const bool limp = motors.size() == kJointCount &&
        std::all_of(motors.begin(), motors.end(), [](const auto& joint) { return joint.kp == 0.f; });
    watch_.onCommand(limp, *t);
  });
  packet_.cmd_type = LowCmd::CMD_TYPE_SERIAL;
  packet_.motor_cmd.resize(kJointCount);

  states_ = create_subscription<RobotStates>("/robot_states", 10, [this](const RobotStates& s) {
    const auto t = stamp();
    if (!t) return;
    mode_time_ = *t;
    mode_ = static_cast<RobotMode>(s.current_mode);
    if (active_ && mode_ != RobotMode::kCustom) control(false, mode_time_);
  });
  const auto sensor = rclcpp::SensorDataQoS().keep_last(1);
  goal_ = create_subscription<Goal>(names.goal, sensor, [this](const Goal& m) {
    const auto t = stamp();
    if (!t) return;
    GoalMessage goal;
    if (!decodeGoal(m.linear.x, m.linear.y, m.linear.z, m.angular.x, m.angular.z, &goal)) return;
    auto& topic = received_.topics;
    topic.goal_time = *t;
    topic.goal_x = narrow(goal.x);
    topic.goal_y = narrow(goal.y);
    topic.goal_theta = narrow(goal.theta);
    topic.goal_kick = goal.kick;
    topic.goal_getup = goal.getup;
    ++goals_;
  });
  head_ = create_subscription<Head>(names.head, sensor, [this](const Head& m) {
    const auto t = stamp();
    if (!t) return;
    if (!motion_input::finite(m.x, m.y, m.z)) return;
    received_.head_time = *t;
    received_.head_pitch = narrow(m.y);
    received_.head_yaw = narrow(m.z);
  });
  ball_ = create_subscription<Ball>(names.ball, sensor, [this](const Ball& m) {
    const auto t = stamp();
    if (!t) return;
    if (!motion_input::finite(m.x, m.y, m.confidence) || narrow(m.confidence) < kBallMinConfidence) return;
    received_.ball_time = *t;
    received_.ball_x = narrow(m.x);
    received_.ball_y = narrow(m.y);
    ++balls_;
  });
  joints_ = create_subscription<LowState>("/low_state", sensor, [this](const LowState& m) { receive(m); });
  if (std::string(joints_->get_topic_name()) != "/studio/device/low_state")
    throw std::runtime_error("Expected the Studio device sensor remap");

  // ROS 시간 타이머는 센서가 사라진 동안에도 동작하고, 시뮬레이션 일시정지 중에는 만료되지 않는다.
  watchdog_ = rclcpp::create_timer(this, get_clock(), Runner::kTick, [this] {
    const auto t = stamp();
    if (t && measured_.count && *t - last_tick_ >= std::chrono::duration<double>(Runner::kTick).count())
      control(false, *t);
  });
}

std::optional<double> Simulation::stamp() {
  if (!get_parameter("use_sim_time").as_bool()) throw std::runtime_error("Simulation clock disabled");
  return clockStamp(get_clock()->now().nanoseconds(), now_ns_);
}

void Simulation::requestCustom(double t) {
  auto request = std::make_shared<Rpc::Request>();
  request->msg.api_id = 2000;
  request->msg.body = R"({"mode":3})";
  rpc_->async_send_request(request, [this](rclcpp::Client<Rpc>::SharedFuture response) {
    if (response.get()->msg.status != 0) throw std::runtime_error("SDK rejected Custom");
    acknowledged_ = true;
  });
  requested_ = true;
  requested_time_ = t;
}

void Simulation::receive(const LowState& sample) {
  const auto t = stamp();
  if (!t) return;
  ++samples_;
  const auto state = decode(sample);
  if (!state) {
    ++runner_.bad_states_;
    return;  // 잘못된 표본을 버리고, 마지막 정상 표본의 감시 시각은 그대로 둔다.
  }
  // 진단은 표본과 실행 간격을 보기만 한다. 같은 시각의 입력도 실물과 같이 전달한다.
  if (last_sample_ns_ == now_ns_) ++duplicates_;
  if (last_sample_ns_ >= 0) max_gap_ns_ = std::max(max_gap_ns_, now_ns_ - last_sample_ns_);
  last_sample_ns_ = now_ns_;
  measured_.joints = *state;
  ++measured_.count;
  state_time_ = *t;
  control(true, *t);
}

void Simulation::control(bool fresh, double t) {
  last_tick_ = t;
  auto sensors = Runner::sensorStatus(fresh, measured_.count, state_time_, mode_time_, mode_, t);
  operator_input_.expire(runner_.machine_, t);
  const auto writers = count_publishers("/joint_ctrl");
  if (!writers && !requested_) return;
  if (writers != 1) throw std::runtime_error("Expected one joint command writer");

  const auto previous = runner_.shown_;
  // 도움은 현재 토픽의 다른 값과 유효 기간에 영향을 주지 않는 별개 허락이다.
  sensors.getup_allowed = auto_getup_ && previous == MotionState::kFallen;
  const auto steps = runner_.steps_;
  const auto command = runner_.controlStep(measured_, received_, sensors, t);
  if (!runner_.policy_started_) last_step_ns_ = -1;
  if (steps != runner_.steps_) {
    // 첫 호출과 정책을 다시 켜기 전의 공백은 제외한다. StepTimer를 건드리지 않는 간격 추정치다.
    constexpr int64_t period_ns = static_cast<int64_t>(kPolicyDt * 1e9);
    if (last_step_ns_ >= 0 && now_ns_ - last_step_ns_ >= 2 * period_ns)
      missed_ += (now_ns_ - last_step_ns_) / period_ns - 1;
    last_step_ns_ = now_ns_;
  }
  if (!command) return;
  publish(*command);
  if (previous != runner_.shown_ && runner_.shown_ == MotionState::kLimp) runner_.loadPrepare();
  recovery_.transition(previous, runner_.shown_);
  if (previous != runner_.shown_)
    RCLCPP_INFO(get_logger(), "state=%d sim_ns=%ld", static_cast<int>(runner_.shown_), now_ns_);
  if (!active_ && acknowledged_ && sensors.mode == RobotMode::kCustom) {
    // 진입 감시는 이 요청 한 번에만 쓴다. 이후에도 매 제어 주기마다 발행자 수를 확인한다.
    active_ = true;
    observed_commands_.reset();
  }
  report(active_ && runner_.shown_ == MotionState::kPolicy && runner_.policy_started_);
  if (!requested_ && sensors.mode == RobotMode::kPrepare && sensors.low_state_ok && fresh &&
      rpc_->service_is_ready() && commands_->get_subscription_count() > 1 &&
      watch_.check(t) == CommandWatch::Verdict::kSafe) {
    requestCustom(t);
  }
  if (requested_ && !active_ && t - requested_time_ >= 3.0)
    throw std::runtime_error("Custom response timeout");
}

void Simulation::publish(const JointCommand& command) {
  for (size_t i = 0; i < kJointCount; ++i) {
    auto& joint = packet_.motor_cmd[i];
    joint.q = command.q[i];
    joint.kp = command.kp[i];
    joint.kd = command.kd[i];
    joint.weight = 0.f;
  }
  commands_->publish(packet_);
  ++writes_;
}

void Simulation::report(bool ready) {
  const auto ns = now_ns_;
  if (reported_ != runner_.shown_ || ready != ready_ || ns >= next_recovery_) {
    Recovery message;
    message.data = recovery_.encode(runner_.shown_, ready, ns, active_, auto_getup_);
    recovery_pub_->publish(message);
    reported_ = runner_.shown_;
    next_recovery_ = ns + 200'000'000;
  }
  if (ready != ready_ || ns >= next_report_) {
    Ready value;
    value.data = ready;
    ready_pub_->publish(value);
    ready_ = ready;
    next_report_ = ns + 100'000'000;
  }
  if (ns >= next_log_) {
    const auto& goal = runner_.last_goal_;
    RCLCPP_INFO(get_logger(), "sim_ns=%ld writes=%lu steps=%lu missed=%lu goals=%lu target=%.2f,%.2f,%.2f balls=%lu kick_ticks=%lu missed_estimate=true",
                ns, writes_, runner_.steps_, missed_, goals_, goal.x, goal.y, goal.theta, balls_, runner_.kick_ticks_);
    RCLCPP_INFO(get_logger(), "samples=%lu duplicate_clock=%lu max_gap_ns=%ld invalid=%d getup_steps=%lu",
                samples_, duplicates_, max_gap_ns_, runner_.bad_states_.load(), runner_.getup_steps_);
    max_gap_ns_ = 0;
    next_log_ = ns + 1'000'000'000;
  }
}

void Simulation::stop() {
  if (!now_ns_) return;
  if (active_ && mode_ == RobotMode::kCustom && measured_.count && count_publishers("/joint_ctrl") == 1)
    publish(limpCommand(measured_.joints.q));
  if (rclcpp::ok() && mode_ == RobotMode::kCustom && rpc_->service_is_ready()) {
    // 종료 시 SDK가 먼저 사라질 수 있으므로 전환을 확인한 것으로 기록하지 않는다.
    auto request = std::make_shared<Rpc::Request>();
    request->msg.api_id = 2000;
    request->msg.body = R"({"mode":0})";
    rpc_->async_send_request(request);
  }
  report(false);
}
