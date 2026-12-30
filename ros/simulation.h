#pragma once

#include "motion/runner.h"
#include "ros/recovery_report.h"
#include "ros/operator_buttons.h"
#include "guard/command_watch.h"

#include <booster_interface/msg/low_cmd.hpp>
#include <booster_interface/msg/low_state.hpp>
#include <booster_interface/msg/robot_states_msg.hpp>
#include <booster_interface/srv/rpc_service.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <vision_interface/msg/ball.hpp>

// 단일 executor에서 ROS 입력과 Runner의 제어 단계를 순서대로 처리한다.
class Simulation : public rclcpp::Node {
 public:
  Simulation(const Config& config, const TopicNames& names);
  void stop();

 private:
  using LowCmd = booster_interface::msg::LowCmd;
  using LowState = booster_interface::msg::LowState;
  using RobotStates = booster_interface::msg::RobotStatesMsg;
  using Rpc = booster_interface::srv::RpcService;
  using Goal = geometry_msgs::msg::Twist;
  using Head = geometry_msgs::msg::Vector3;
  using Ball = vision_interface::msg::Ball;
  using Ready = std_msgs::msg::Bool;
  using OperatorButton = std_msgs::msg::UInt8;
  using Recovery = std_msgs::msg::String;

  std::optional<double> stamp();
  void requestCustom(double t);
  void receive(const LowState& message);
  void control(bool fresh, double t);
  void publish(const JointCommand& command);
  void report(bool ready);

  Runner runner_;
  Runner::Measured measured_;
  Runner::Received received_;
  CommandWatch watch_;
  RecoveryReport recovery_;
  bool auto_getup_ = false;
  OperatorButtons operator_input_;
  double mode_time_ = -1, state_time_ = -1, last_tick_ = -1, requested_time_ = -1;
  int64_t now_ns_ = 0;
  RobotMode mode_ = RobotMode::kUnknown;
  bool requested_ = false, acknowledged_ = false, active_ = false, ready_ = false;
  int64_t next_report_ = 0, next_log_ = 0;
  int64_t last_sample_ns_ = -1, max_gap_ns_ = 0, last_step_ns_ = -1;
  uint64_t duplicates_ = 0, missed_ = 0;
  uint64_t samples_ = 0, writes_ = 0, goals_ = 0, balls_ = 0;
  LowCmd packet_;
  rclcpp::Client<Rpc>::SharedPtr rpc_;
  rclcpp::Publisher<LowCmd>::SharedPtr commands_;
  rclcpp::Publisher<Ready>::SharedPtr ready_pub_;
  rclcpp::Publisher<Recovery>::SharedPtr recovery_pub_;
  rclcpp::Subscription<OperatorButton>::SharedPtr buttons_;
  rclcpp::Subscription<LowCmd>::SharedPtr observed_commands_;
  int64_t next_recovery_ = 0;
  MotionState reported_ = MotionState::kEmergency;
  rclcpp::Subscription<RobotStates>::SharedPtr states_;
  rclcpp::Subscription<LowState>::SharedPtr joints_;
  rclcpp::Subscription<Goal>::SharedPtr goal_;
  rclcpp::Subscription<Head>::SharedPtr head_;
  rclcpp::Subscription<Ball>::SharedPtr ball_;
  rclcpp::TimerBase::SharedPtr watchdog_;
};
