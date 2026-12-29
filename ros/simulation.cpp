#include "ros/simulation.h"
#include "motion/limp.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace {
bool validNumber(double value) { return std::isfinite(value) && std::isfinite(static_cast<float>(value)); }

JointState decode(const booster_interface::msg::LowState& sample) {
  if (sample.motor_state_serial.size() != kJointCount) throw std::runtime_error("Expected 22 serial joints");
  JointState s;
  for (size_t i = 0; i < kJointCount; ++i) {
    s.q[i] = sample.motor_state_serial[i].q;
    s.dq[i] = sample.motor_state_serial[i].dq;
  }
  s.roll = sample.imu_state.rpy[0];
  s.pitch = sample.imu_state.rpy[1];
  s.yaw = sample.imu_state.rpy[2];
  s.gyro = sample.imu_state.gyro;
  const auto valid = [](float v) { return std::isfinite(v); };
  if (!std::all_of(s.q.begin(), s.q.end(), valid) || !std::all_of(s.dq.begin(), s.dq.end(), valid) ||
      !valid(s.roll) || !valid(s.pitch) || !valid(s.yaw) || !std::all_of(s.gyro.begin(), s.gyro.end(), valid))
    throw std::runtime_error("Invalid simulated LowState");
  return s;
}
}  // namespace

Simulation::Simulation(const Config& config, const TopicNames& names)
    : Node("studio_motion", rclcpp::NodeOptions().enable_rosout(false)), runner_(config) {
  if (!get_parameter("use_sim_time").as_bool()) throw std::runtime_error("Studio motion requires use_sim_time");
  rcl_interfaces::msg::ParameterDescriptor startup_only;
  startup_only.read_only = true;
  runner_.studio_auto_getup_ = declare_parameter<bool>("studio_auto_getup", true, startup_only);
  RCLCPP_INFO(get_logger(), "studio_auto_getup=%s", runner_.studio_auto_getup_ ? "true" : "false");
  rpc_ = create_client<Rpc>("/booster_rpc_service");
  commands_ = create_publisher<LowCmd>("/joint_ctrl", 1);
  ready_pub_ = create_publisher<Ready>("/studio/motion_ready", 1);
  packet_.cmd_type = LowCmd::CMD_TYPE_SERIAL;
  packet_.motor_cmd.resize(kJointCount);

  states_ = create_subscription<RobotStates>("/robot_states", 10, [this](const RobotStates& s) {
    stamp();
    mode_ = static_cast<RobotMode>(s.current_mode);
    runner_.sim_.mode();
    if (active_ && mode_ != RobotMode::kCustom) throw std::runtime_error("Lost simulated Custom mode");
  });
  const auto sensor = rclcpp::SensorDataQoS().keep_last(1);
  goal_ = create_subscription<Goal>(names.goal, sensor, [this](const Goal& m) {
    if (!validNumber(m.linear.x) || !validNumber(m.linear.y) || !validNumber(m.linear.z) || !validNumber(m.angular.x) || !validNumber(m.angular.z)) return;
    auto& topic = received_.topics;
    topic.goal_time = stamp();
    topic.goal_x = m.linear.x;
    topic.goal_y = m.linear.y;
    topic.goal_theta = m.angular.z;
    topic.goal_kick = m.linear.z >= .5;
    topic.goal_getup = m.angular.x >= .5;
    ++goals_;
  });
  head_ = create_subscription<Head>(names.head, sensor, [this](const Head& m) {
    if (!validNumber(m.y) || !validNumber(m.z)) return;
    received_.head_time = stamp();
    received_.head_pitch = m.y;
    received_.head_yaw = m.z;
  });
  ball_ = create_subscription<Ball>(names.ball, sensor, [this](const Ball& m) {
    if (!validNumber(m.confidence) || m.confidence < kBallMinConfidence || !validNumber(m.x) || !validNumber(m.y)) return;
    received_.ball_time = stamp();
    received_.ball_x = m.x;
    received_.ball_y = m.y;
    ++balls_;
  });
  joints_ = create_subscription<LowState>("/low_state", sensor, [this](const LowState& m) { receive(m); });
  if (std::string(joints_->get_topic_name()) != "/studio/device/low_state")
    throw std::runtime_error("Expected the Studio device sensor remap");

  // ROS 시간 타이머는 센서가 사라진 동안에도 동작하고, 시뮬레이션 일시정지 중에는 만료되지 않는다.
  watchdog_ = rclcpp::create_timer(this, get_clock(), std::chrono::milliseconds(20), [this] { stamp(); });
}

double Simulation::stamp() {
  if (!get_parameter("use_sim_time").as_bool()) throw std::runtime_error("Simulation clock disabled");
  runner_.sim_.observe(get_clock()->now().nanoseconds());
  return runner_.sim_.seconds();
}

void Simulation::requestCustom() {
  auto request = std::make_shared<Rpc::Request>();
  request->msg.api_id = 2000;
  request->msg.body = R"({"mode":3})";
  rpc_->async_send_request(request, [this](rclcpp::Client<Rpc>::SharedFuture response) {
    if (response.get()->msg.status != 0) throw std::runtime_error("SDK rejected Custom");
    acknowledged_ = true;
  });
  requested_ = true;
  runner_.sim_.request();
}

void Simulation::receive(const LowState& sample) {
  auto& clock = runner_.sim_;
  const double t = stamp();
  ++samples_;
  if (!clock.sample()) {
    ++duplicates_;
    return;
  }
  measured_.joints = decode(sample);
  ++measured_.count;
  Sensors sensors;
  sensors.mode = clock.modeFresh() ? mode_ : RobotMode::kUnknown;
  sensors.low_state_ok = true;
  if (!requested_ && sensors.mode == RobotMode::kPrepare && rpc_->service_is_ready() &&
      commands_->get_subscription_count() > 0) {
    if (count_publishers("/joint_ctrl") != 1) throw std::runtime_error("Multiple joint command writers");
    // 실제 상태 규칙이 먼저 Prepare를 보아야 Custom에서 비상을 벗어날 수 있다.
    runner_.machine_.update(sensors, t);
    requestCustom();
  }
  if (!acknowledged_ || sensors.mode != RobotMode::kCustom) {
    if (active_) throw std::runtime_error("Lost simulated Custom mode");
    return;
  }
  // 첫 발행에서 DDS 연결이 늦어져도 다음의 새 표본 전에는 준비 자세로 가지 않는다.
  const bool first = !active_;
  const auto check_start = std::chrono::steady_clock::now();
  if (count_publishers("/joint_ctrl") != 1) throw std::runtime_error("Multiple joint command writers");
  const auto checked = std::chrono::steady_clock::now();
  active_ = true;
  if (!first && !clock.active()) {
    clock.activate();
    RCLCPP_INFO(get_logger(), "fresh_feedback sim_ns=%ld first_gap_ns=%ld samples=%lu writes=%lu",
                clock.ns(), clock.initialGap(), samples_, writes_);
  }
  const auto previous = runner_.shown_;
  const auto command = runner_.controlStep(measured_, received_, sensors, t);
  if (!command || runner_.shown_ == MotionState::kEmergency) throw std::runtime_error("Unconfirmed Custom transition");
  if (runner_.policy_failed_) throw std::runtime_error("Invalid walk_kick inference");
  if (first) {
    if (runner_.shown_ != MotionState::kLimp) throw std::runtime_error("Expected initial simulated limp");
    clock.firstLimp();
  }
  const auto before_write = std::chrono::steady_clock::now();
  publish(*command);
  const auto written = std::chrono::steady_clock::now();
  report(runner_.shown_ == MotionState::kPolicy && clock.steps > 0);
  if (first) {
    const auto elapsed = [](auto a, auto b) { return std::chrono::duration<double, std::milli>(b - a).count(); };
    RCLCPP_INFO(get_logger(), "first_limp graph_ms=%.3f command_ms=%.3f report_ms=%.3f",
                elapsed(check_start, checked), elapsed(before_write, written), elapsed(written, std::chrono::steady_clock::now()));
  }
  if (runner_.shown_ != previous)
    RCLCPP_INFO(get_logger(), "state=%d sim_ns=%ld", static_cast<int>(runner_.shown_), clock.ns());
  if (first) {
    // DDS 쓰기와 최초 상태 보고 중에도 다른 스레드에서 /clock이 진행된다.
    stamp();
    clock.limpPublished();
  }
}

void Simulation::publish(const JointCommand& command) {
  for (size_t i = 0; i < kJointCount; ++i) {
    auto& joint = packet_.motor_cmd[i];
    joint.q = command.q[i];
    joint.kp = command.kp[i];
    joint.kd = command.kd[i];
  }
  commands_->publish(packet_);
  ++writes_;
}

void Simulation::report(bool ready) {
  auto& clock = runner_.sim_;
  const auto ns = clock.ns();
  if (ready != ready_ || ns >= next_report_) {
    Ready value;
    value.data = ready;
    ready_pub_->publish(value);
    ready_ = ready;
    next_report_ = ns + 100'000'000;
  }
  if (ns >= next_log_) {
    const auto& goal = runner_.last_goal_;
    RCLCPP_INFO(get_logger(), "sim_ns=%ld writes=%lu steps=%lu missed=%lu goals=%lu target=%.2f,%.2f,%.2f balls=%lu kick_ticks=%lu",
                ns, writes_, clock.steps, clock.missed, goals_, goal.x, goal.y, goal.theta, balls_, runner_.kick_ticks_);
    RCLCPP_INFO(get_logger(), "samples=%lu duplicate_clock=%lu max_gap_ns=%ld getup_steps=%lu getup_missed=%lu",
                samples_, duplicates_, clock.max_gap, clock.getup_steps, clock.getup_missed);
    clock.max_gap = 0;
    next_log_ = ns + 1'000'000'000;
  }
}

void Simulation::stop() {
  if (active_ && mode_ == RobotMode::kCustom && measured_.count && count_publishers("/joint_ctrl") == 1)
    publish(limpCommand(measured_.joints.q));
  report(false);
}
