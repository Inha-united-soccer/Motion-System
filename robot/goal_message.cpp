#include "robot/goal_message.h"

#include <cmath>

#include "robot/cdr_reader.h"

bool parseGoalMessage(const unsigned char* data, std::size_t length, GoalMessage* goal) {
  constexpr double kKickOn = 0.5;  // linear.z가 이 이상이면 킥
  CdrReader in(data, length);
  const double x = in.read<double>(), y = in.read<double>(), kick = in.read<double>();  // linear
  in.read<double>();                                                                     // angular.x
  in.read<double>();                                                                     // angular.y
  const double theta = in.read<double>();                                                // angular.z
  if (!in.ok || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(kick) || !std::isfinite(theta)) return false;
  *goal = GoalMessage{x, y, theta, kick >= kKickOn};
  return true;
}
