#include "robot/goal_message.h"

#include <cmath>

#include "robot/cdr_reader.h"

bool parseGoalMessage(const unsigned char* data, std::size_t length, GoalMessage* goal) {
  CdrReader in(data, length);
  const double x = in.read<double>(), y = in.read<double>(), kick = in.read<double>();  // linear
  const double getup = in.read<double>();                                                // angular.x
  in.read<double>();                                                                     // angular.y
  const double theta = in.read<double>();                                                // angular.z
  return in.ok && decodeGoal(x, y, kick, getup, theta, goal);
}

bool decodeGoal(double x, double y, double kick, double getup, double theta, GoalMessage* goal) {
  constexpr double kKickOn = 0.5;   // linear.z가 이 이상이면 킥
  constexpr double kGetUpOn = 0.5;  // angular.x가 이 이상이면 일어나도 된다
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(kick) || !std::isfinite(theta) || !std::isfinite(getup)) {
    return false;
  }
  *goal = GoalMessage{x, y, theta, kick >= kKickOn, getup >= kGetUpOn};
  return true;
}
