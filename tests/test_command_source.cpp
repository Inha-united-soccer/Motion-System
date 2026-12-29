#include <cmath>
#include "motion/command_source.h"
#include "check.h"
static bool near(float a, float b) { return std::fabs(a - b) < 1e-4f; }
static Joystick joy(float forward, float left, float aim_left = 0, float aim_forward = 0, bool lb = false) {
  Joystick j; j.connected = true; j.move_forward = forward; j.move_left = left; j.aim_left = aim_left; j.aim_forward = aim_forward; j.lb = lb; return j;
}
static TopicInput goal(float x, float y, float theta, double time) { TopicInput t; t.goal_x = x; t.goal_y = y; t.goal_theta = theta; t.goal_time = time; return t; }
int main() {
  const TopicInput none;
  { CommandSource s({}); auto c = s.choose(Joystick{}, none, 0, 10); CHECK(c.x == 0 && c.y == 0 && c.theta == 0 && !c.kick); }   // 아무것도 없으면 0 0 0
  { using From = CommandSource::Source; CommandSource s({});                                                                       // 어느 쪽을 골랐는지
    s.choose(Joystick{}, none, 0, 10); CHECK(s.source() == From::kNone);
    s.choose(joy(1, 0), none, 0, 10); CHECK(s.source() == From::kJoystick);
    s.choose(joy(0, 0), goal(1, 0, 0, 9.9), 0, 10); CHECK(s.source() == From::kTopic);
    s.choose(joy(0, 0, 0, 0, true), none, 0, 10); CHECK(s.source() == From::kJoystick);
    TopicInput k = goal(0, 0, 0, 9.9); k.goal_kick = true; s.choose(Joystick{}, k, 0, 10); CHECK(s.source() == From::kTopic); }
  { CommandSource s({}); auto c = s.choose(joy(1, 0), none, 0, 10); CHECK(c.x == 1 && c.y == 0 && c.theta == 0 && !c.kick); }    // 앞으로 끝까지 → 1 0 0
  { CommandSource s({}); auto c = s.choose(joy(-0.5f, 0.2f, -1), none, 0, 10); CHECK(near(c.x, -0.5f) && near(c.y, 0.2f) && near(c.theta, -1)); }
  { CommandSettings st; st.max_x = 0.5f; st.max_theta = 2; CommandSource s(st); auto c = s.choose(joy(1, 0, 0.5f), none, 0, 10); CHECK(near(c.x, 0.5f) && near(c.theta, 1)); }
  // 켜져 있기만 한 조이스틱은 없는 것과 같다
  { CommandSource s({}); auto c = s.choose(joy(0.05f, -0.09f, 0.09f), goal(2, 0, 0.3f, 9.8), 0, 10); CHECK(c.x == 2 && near(c.theta, 0.3f)); }
  { CommandSource s({}); auto c = s.choose(joy(0, 0), none, 0, 10); CHECK(c.x == 0 && c.y == 0 && c.theta == 0 && !c.kick); }
  { CommandSource s({}); auto c = s.choose(joy(0.5f, 0), goal(2, 0, 0, 9.9), 0, 10); CHECK(near(c.x, 0.5f)); }                   // 입력이 있으면 조이스틱이 먼저
  { CommandSource s({}); auto c = s.choose(Joystick{}, goal(2, 1, 0, 9.4), 0, 10); CHECK(c.x == 0 && c.y == 0); }                // 0.5초 넘게 안 온 토픽
  { CommandSource s({}); auto c = s.choose(Joystick{}, goal(2, 1, 0, 10.5), 0, 10); CHECK(c.x == 0); }                           // 시각이 앞선 토픽은 믿지 않는다
  { CommandSource s({}); auto c = s.choose(Joystick{}, goal(NAN, 0, 0, 9.9), 0, 10); CHECK(c.x == 0); }                          // 숫자가 아닌 값
  { Joystick off = joy(1, 0, 0, 0, true); off.connected = false; CommandSource s({}); auto c = s.choose(off, none, 0, 10); CHECK(c.x == 0 && !c.kick); }  // 빠진 조이스틱
  // 킥: LB를 누르는 순간의 오른쪽 스틱 방향을 기억한다. 몸이 돌아도 찰 방향은 그대로이다
  { CommandSource s({}); auto c = s.choose(joy(1, 0, 1, 0, true), none, 0, 10);
    CHECK(c.kick && c.kick_once && near(c.kick_theta, 1.5708f) && c.x == 0 && c.theta == 0);                                     // 누르는 동안 스틱으로 걷지 않는다
    c = s.choose(joy(0, 0, 0, 0, true), none, 0.5f, 10.02); CHECK(c.kick && near(c.kick_theta, 1.0708f));
    c = s.choose(joy(0, 0), none, 0.5f, 10.04); CHECK(!c.kick);
    c = s.choose(joy(0, 0, -1, 0, true), none, 0.5f, 10.06); CHECK(c.kick && near(c.kick_theta, -1.5708f)); }                    // 다시 누르면 방향을 새로 잡는다
  { CommandSource s({}); auto c = s.choose(joy(0, 0, 0.2f, 0.1f, true), none, 0, 10); CHECK(c.kick && c.kick_theta == 0); }      // 0.3보다 덜 밀었으면 앞
  { CommandSettings st; st.kick_button = "rt"; CommandSource s(st); Joystick j = joy(0, 0); j.rt = true; CHECK(s.choose(j, none, 0, 10).kick);
    j.rt = false; j.lb = true; CHECK(!s.choose(j, none, 0, 10.02).kick); }
  // 킥은 걷기와 같은 토픽으로 온다. 킥 신호가 켜지면 theta가 찰 방향이고, x, y는 쓰지 않는다
  { TopicInput t = goal(1, 2, -0.4f, 9.9); t.goal_kick = true;
    CommandSource s({}); auto c = s.choose(Joystick{}, t, 0, 10);
    CHECK(c.kick && !c.kick_once && near(c.kick_theta, -0.4f));                                                                    // 토픽의 킥은 다시 누를 필요가 없다
    CHECK(c.x == 0 && c.y == 0 && c.theta == 0);                                                                                    // 찰 방향을 걷기 목표로 쓰지 않는다. 공이 안 보이는 동안은 제자리이다
    t.goal_time = 9.0; CHECK(!s.choose(Joystick{}, t, 0, 10).kick);                                                                 // 0.5초 넘게 안 왔다
    t.goal_time = 9.9; t.goal_theta = NAN; CHECK(!s.choose(Joystick{}, t, 0, 10).kick);
    t.goal_theta = 0.3f; t.goal_x = 3e38f; t.goal_y = NAN; c = s.choose(Joystick{}, t, 0, 10); CHECK(!c.kick && c.x == 0); }       // 숫자가 아닌 값이 하나라도 있으면 버린다
  // 킥 신호가 꺼지면 같은 값이 걷기 목표가 된다
  { TopicInput t = goal(1, 2, -0.4f, 9.9); CommandSource s({}); auto c = s.choose(Joystick{}, t, 0, 10);
    CHECK(!c.kick && c.x == 1 && c.y == 2 && near(c.theta, -0.4f)); }

  // 검토 I1: 정책을 다시 켜면 예전에 누르고 있던 킥과 그 방향은 잊는다
  { CommandSource s({}); s.choose(joy(0, 0, 0, 0, true), none, 0, 10); s.reset();
    auto c = s.choose(joy(0, 0, 0, 0, true), none, 2.0f, 20); CHECK(c.kick && near(c.kick_theta, 0)); }
  // 값의 크기에는 제한이 없다. 10 m, 10 rad를 넘는 목표와 찰 방향도 그대로 쓴다 (사용자 결정 2026-12-29)
  { CommandSource s({}); auto c = s.choose(Joystick{}, goal(11, -25, 12, 9.9), 0, 10); CHECK(c.x == 11 && c.y == -25 && c.theta == 12);
    TopicInput t = goal(0, 0, 50, 9.9); t.goal_kick = true; c = s.choose(Joystick{}, t, 0, 10); CHECK(c.kick && c.kick_theta == 50); }
  // 숫자가 아닌 값(무한대 포함)만 버린다
  { CommandSource s({}); CHECK(s.choose(Joystick{}, goal(INFINITY, 0, 0, 9.9), 0, 10).x == 0);
    CHECK(s.choose(Joystick{}, goal(1, 0, -INFINITY, 9.9), 0, 10).x == 0);
    TopicInput t = goal(0, 0, NAN, 9.9); t.goal_kick = true; CHECK(!s.choose(Joystick{}, t, 0, 10).kick); }
  // 계산이 넘칠 만큼 큰 값은 방향을 그대로 두고 거리만 줄여서 쓴다 (검토 M9: 3e38이 숫자가 아닌 값을 만들었다)
  { CommandSource s({}); auto c = s.choose(Joystick{}, goal(3e38f, 3e38f, 0, 9.9), 0, 10);
    CHECK(std::isfinite(c.x) && c.x > 100 && near(c.x / c.y, 1) && std::isfinite(std::hypot(c.x, c.y) * 4));
    c = s.choose(Joystick{}, goal(-3e38f, 1e30f, 0, 9.9), 0, 10); CHECK(c.x < -100 && std::fabs(c.y) < 1e-3f); }
  // ---- 일어나기 신호 ----
  // BT의 허락: 최근(0.5초 안)에 온 goal의 angular.x가 켜져 있어야 한다. 걷기·킥 값은 보지 않는다
  { CommandSource s({}); TopicInput t = goal(0, 0, 0, 9.9); CHECK(!s.getUpSignal(Joystick{}, t, 10).allowed);
    t.goal_getup = true; CHECK(s.getUpSignal(Joystick{}, t, 10).allowed);
    t.goal_time = 9.5; CHECK(s.getUpSignal(Joystick{}, t, 10).allowed);
    t.goal_time = 9.49; CHECK(!s.getUpSignal(Joystick{}, t, 10).allowed);       // 0.5초 넘게 끊겼다
    t.goal_time = -1; CHECK(!s.getUpSignal(Joystick{}, t, 10).allowed);         // 받은 적이 없다
    t.goal_time = 10.2; CHECK(!s.getUpSignal(Joystick{}, t, 10).allowed);       // 지금보다 앞선 시각은 믿지 않는다
    t = goal(NAN, 3e38f, NAN, 9.9); t.goal_getup = true; t.goal_kick = true; CHECK(s.getUpSignal(Joystick{}, t, 10).allowed);
    CHECK(!s.getUpSignal(Joystick{}, t, 10).pressed); }
  { CommandSettings c; c.timeout_s = 1.0; CommandSource s(c); TopicInput t = goal(0, 0, 0, 9.2); t.goal_getup = true;
    CHECK(s.getUpSignal(Joystick{}, t, 10).allowed); }                           // 시간 제한은 설정을 따른다
  // 조이스틱 rb: 누른 순간에만 한 번
  { CommandSource s({}); Joystick j = joy(0, 0); CHECK(!s.getUpSignal(j, none, 1).pressed);
    j.rb = true; CHECK(s.getUpSignal(j, none, 1.002).pressed);                  // 누른 순간
    CHECK(!s.getUpSignal(j, none, 1.004).pressed && !s.getUpSignal(j, none, 3).pressed);   // 누르고 있는 동안에는 아니다
    j.rb = false; CHECK(!s.getUpSignal(j, none, 3.1).pressed);
    j.rb = true; CHECK(s.getUpSignal(j, none, 3.2).pressed);                    // 뗐다 다시 누르면 다시
    CHECK(!s.getUpSignal(j, none, 3.2).allowed); }                              // 허락(BT)과는 따로이다
  { CommandSource s({}); Joystick j; j.rb = true; CHECK(!s.getUpSignal(j, none, 1).pressed); }   // 연결되지 않은 조이스틱
  // 검토할 것 4: rb가 눌린 채로 연결되면 누른 순간이 아니다. 뗐다 다시 눌러야 한다
  { CommandSource s({}); Joystick j; j.rb = true; s.getUpSignal(j, none, 1);
    j.connected = true; CHECK(!s.getUpSignal(j, none, 1.1).pressed && !s.getUpSignal(j, none, 1.2).pressed);
    j.rb = false; s.getUpSignal(j, none, 1.3); j.rb = true; CHECK(s.getUpSignal(j, none, 1.4).pressed); }
  { CommandSource s({}); Joystick j = joy(0, 0); s.getUpSignal(j, none, 0.9); j.rb = true; CHECK(s.getUpSignal(j, none, 1).pressed);   // 누른 채로 끊겼다 다시 연결
    j.connected = false; s.getUpSignal(j, none, 2); j.connected = true; CHECK(!s.getUpSignal(j, none, 3).pressed); }
  { CommandSource s({}); Joystick j = joy(0, 0); CHECK(!s.getUpSignal(j, none, 1).pressed);                // 처음 본 순간부터 눌려 있었다
    CommandSource s2({}); j.rb = true; CHECK(!s2.getUpSignal(j, none, 1).pressed); }
  // reset()을 불러도 누르고 있는 rb가 다시 "누른 순간"이 되지 않는다
  { CommandSource s({}); Joystick j = joy(0, 0); s.getUpSignal(j, none, 1); j.rb = true; CHECK(s.getUpSignal(j, none, 1.1).pressed);
    s.reset(); CHECK(!s.getUpSignal(j, none, 1.2).pressed); }
  // rb는 걷기·킥 명령에 영향이 없다
  { CommandSource s({}); Joystick j = joy(0, 0); j.rb = true; auto c = s.choose(j, none, 0, 10); CHECK(!c.kick && c.x == 0 && s.source() == CommandSource::Source::kNone); }
}
