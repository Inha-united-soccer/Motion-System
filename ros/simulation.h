#pragma once

#include "motion/runner.h"
#include "ros/sim_time.h"

#include <booster_interface/msg/low_cmd.hpp>
#include <booster_interface/msg/low_state.hpp>
#include <booster_interface/msg/robot_states_msg.hpp>
#include <booster_interface/srv/rpc_service.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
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

  double stamp();
  void requestCustom();
  void receive(const LowState& message);
  void publish(const JointCommand& command);
  void report(bool ready);

  Runner runner_;
  Runner::Measured measured_;
  Runner::Received received_;
  RobotMode mode_ = RobotMode::kUnknown;
  bool requested_ = false, acknowledged_ = false, active_ = false, ready_ = false;
  int64_t next_report_ = 0, next_log_ = 0;
  uint64_t samples_ = 0, duplicates_ = 0, writes_ = 0, goals_ = 0, balls_ = 0;
  LowCmd packet_;
  rclcpp::Client<Rpc>::SharedPtr rpc_;
  rclcpp::Publisher<LowCmd>::SharedPtr commands_;
  rclcpp::Publisher<Ready>::SharedPtr ready_pub_;
  rclcpp::Subscription<RobotStates>::SharedPtr states_;
  rclcpp::Subscription<LowState>::SharedPtr joints_;
  rclcpp::Subscription<Goal>::SharedPtr goal_;
  rclcpp::Subscription<Head>::SharedPtr head_;
  rclcpp::Subscription<Ball>::SharedPtr ball_;
  rclcpp::TimerBase::SharedPtr watchdog_;
};
