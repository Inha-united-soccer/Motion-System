#pragma once
#include <cstddef>

// BT가 보내는 걷기·킥 명령과 일어나기 허락 한 개. geometry_msgs/msg/Twist에 담겨 온다. 좌표는 보내는 순간의 로봇 몸 기준이다.
//   linear.x  → x      목표까지 앞으로 남은 거리 (m)
//   linear.y  → y      목표까지 왼쪽으로 남은 거리 (m)
//   angular.z → theta  걷기: 남은 회전각, 킥: 찰 방향 (rad, 왼쪽이 +)
//   linear.z  → kick   0.5 이상이면 킥
//   angular.x → getup  0.5 이상이면 "넘어졌을 때 스스로 일어나도 된다". BT가 매번 지금 값을 넣어 보낸다
//   angular.y는 쓰지 않는다
struct GoalMessage {
  double x = 0, y = 0, theta = 0;
  bool kick = false;
  bool getup = false;
};

// ROS 2가 보낸 바이트(CDR)에서 명령을 읽는다. 바이트의 순서: 머리 4바이트 → linear x, y, z → angular x, y, z (double 6개)
// 길이가 모자라거나 쓰는 칸에 숫자가 아닌 값이 있으면 false를 돌려주고 goal을 바꾸지 않는다.
bool parseGoalMessage(const unsigned char* data, std::size_t length, GoalMessage* goal);

// DDS와 ROS 2가 같은 숫자 검사와 킥·기립 기준을 쓴다.
bool decodeGoal(double x, double y, double kick, double getup, double theta, GoalMessage* goal);
