#include <cmath>
#include <cstring>
#include <vector>
#include "robot/goal_message.h"
#include "check.h"
// ROS 2가 geometry_msgs/msg/Twist를 보낼 때와 같은 바이트를 만든다: 머리 4바이트 + linear x, y, z + angular x, y, z (double 6개)
static std::vector<unsigned char> twist(double lx, double ly, double lz, double ax, double ay, double az, bool little = true) {
  std::vector<unsigned char> bytes = {0x00, static_cast<unsigned char>(little ? 0x01 : 0x00), 0x00, 0x00};
  for (double value : {lx, ly, lz, ax, ay, az}) {
    const auto* p = reinterpret_cast<const unsigned char*>(&value);
    for (std::size_t i = 0; i < 8; ++i) bytes.push_back(little ? p[i] : p[7 - i]);  // 이 시험은 little-endian 컴퓨터에서 돈다
  }
  return bytes;
}
int main() {
  GoalMessage g;
  // 걷기: linear.x → x, linear.y → y, angular.z → theta. 킥 신호(linear.z)가 0이면 걷기이다
  { const auto b = twist(1.5, -0.25, 0, 0, 0, 0.7);
    CHECK(parseGoalMessage(b.data(), b.size(), &g) && g.x == 1.5 && g.y == -0.25 && g.theta == 0.7 && !g.kick); }
  // 킥: linear.z가 0.5 이상이면 킥이다. theta는 그대로 읽는다(찰 방향으로 쓰는 것은 받는 쪽이 정한다)
  { const auto b = twist(0, 0, 1, 0, 0, -0.4); CHECK(parseGoalMessage(b.data(), b.size(), &g) && g.kick && g.theta == -0.4); }
  { const auto b = twist(0, 0, 0.5, 0, 0, 0); CHECK(parseGoalMessage(b.data(), b.size(), &g) && g.kick); }
  { const auto b = twist(0, 0, 0.49, 0, 0, 0); CHECK(parseGoalMessage(b.data(), b.size(), &g) && !g.kick); }
  { const auto b = twist(0, 0, -1, 0, 0, 0); CHECK(parseGoalMessage(b.data(), b.size(), &g) && !g.kick); }
  // 일어나기 허락: angular.x가 0.5 이상이면 켬이다. 걷기·킥 값과 따로 읽는다
  { const auto b = twist(0, 0, 0, 1.0, 0, 0); CHECK(parseGoalMessage(b.data(), b.size(), &g) && g.getup && !g.kick && g.x == 0); }
  { const auto b = twist(0, 0, 0, 0.5, 0, 0); CHECK(parseGoalMessage(b.data(), b.size(), &g) && g.getup); }
  { const auto b = twist(0, 0, 0, 0.49, 0, 0); CHECK(parseGoalMessage(b.data(), b.size(), &g) && !g.getup); }
  { const auto b = twist(1, 2, 1, 0, 0, 0.3); CHECK(parseGoalMessage(b.data(), b.size(), &g) && !g.getup && g.kick); }   // 안 채우면 0이므로 끔
  { const auto b = twist(1, 2, 1, 1, 0, 0.3); CHECK(parseGoalMessage(b.data(), b.size(), &g) && g.getup && g.kick && g.x == 1 && g.theta == 0.3); }
  { const auto b = twist(0, 0, 0, -1, 0, 0); CHECK(parseGoalMessage(b.data(), b.size(), &g) && !g.getup); }
  // 쓰지 않는 칸(angular.y)은 무엇이 와도 상관없다
  { const auto b = twist(2, 3, 0, 0, -9, 1); CHECK(parseGoalMessage(b.data(), b.size(), &g) && g.x == 2 && g.y == 3 && g.theta == 1 && !g.kick && !g.getup); }
  { const auto b = twist(2, 3, 0, 0, NAN, 1); CHECK(parseGoalMessage(b.data(), b.size(), &g) && g.x == 2); }
  // 큰 값도 그대로 읽는다. 크기 제한은 없다
  { const auto b = twist(12.5, -30, 0, 0, 0, 40); CHECK(parseGoalMessage(b.data(), b.size(), &g) && g.x == 12.5 && g.y == -30 && g.theta == 40); }
  // big-endian
  { const auto b = twist(2.0, 3.0, 1.0, 0, 0, 0.25, false);
    CHECK(parseGoalMessage(b.data(), b.size(), &g) && g.x == 2.0 && g.y == 3.0 && g.theta == 0.25 && g.kick); }
  // 숫자가 아닌 값이 든 메시지는 버린다. 킥 신호가 숫자가 아니어도 버린다
  { const auto b = twist(NAN, 0, 0, 0, 0, 0); CHECK(!parseGoalMessage(b.data(), b.size(), &g)); }
  { const auto b = twist(0, INFINITY, 0, 0, 0, 0); CHECK(!parseGoalMessage(b.data(), b.size(), &g)); }
  { const auto b = twist(0, 0, NAN, 0, 0, 0); CHECK(!parseGoalMessage(b.data(), b.size(), &g)); }
  { const auto b = twist(0, 0, 0, 0, 0, NAN); CHECK(!parseGoalMessage(b.data(), b.size(), &g)); }
  { const auto b = twist(0, 0, 0, NAN, 0, 0); CHECK(!parseGoalMessage(b.data(), b.size(), &g)); }       // 일어나기 허락이 숫자가 아니어도 버린다
  { const auto b = twist(0, 0, 0, INFINITY, 0, 0); CHECK(!parseGoalMessage(b.data(), b.size(), &g)); }
  // 버린 메시지는 앞서 읽은 값을 바꾸지 않는다
  { const auto good = twist(1, 2, 0, 0, 0, 3); parseGoalMessage(good.data(), good.size(), &g);
    const auto bad = twist(7, 7, 0, 0, 0, NAN); CHECK(!parseGoalMessage(bad.data(), bad.size(), &g) && g.x == 1 && g.theta == 3); }
  // 길이가 모자라면 버린다
  { auto b = twist(1, 2, 0, 0, 0, 3); b.pop_back(); CHECK(!parseGoalMessage(b.data(), b.size(), &g)); }
  CHECK(!parseGoalMessage(nullptr, 0, &g));
  { const unsigned char three[] = {0, 1, 0}; CHECK(!parseGoalMessage(three, 3, &g)); }
}
