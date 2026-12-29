#pragma once
#include <string>

#include "common/types.h"

struct CommandSettings {
  float deadzone = 0.1f;        // 스틱을 이보다 적게 밀면 0으로 본다
  float kick_deadzone = 0.3f;   // 킥 버튼을 누를 때 오른쪽 스틱을 이보다 적게 밀었으면 앞으로 찬다
  float max_x = 1, max_y = 1, max_theta = 1;  // 스틱을 끝까지 밀었을 때의 목표 (m, m, rad)
  std::string kick_button = "lb";             // lb, lt, rt (rb는 일어나기 신호이다)
  double timeout_s = 0.5;       // 토픽이 이만큼(초) 안 오면 없는 것으로 본다
};

// 토픽으로 마지막에 받은 값과 받은 시각(초). 받은 적이 없으면 시각이 -1이다.
// 걷기와 킥은 한 토픽으로 온다. goal_kick이 켜져 있으면 goal_theta가 찰 방향이고 goal_x, goal_y는 쓰지 않는다.
// goal_getup은 같은 메시지에 실려 오는 일어나기 허락이다.
struct TopicInput {
  float goal_x = 0, goal_y = 0, goal_theta = 0;
  bool goal_kick = false;
  bool goal_getup = false;
  double goal_time = -1;
};

// 넘어진 뒤 일어나도 되는지 알려 주는 신호. 넘어져 누운 상태에서만 쓰인다(motion/motion_state).
struct GetUpSignal {
  bool allowed = false;  // BT: 최근(timeout_s 안)에 온 goal의 angular.x가 켜져 있다. 지금 값이다
  bool pressed = false;  // 조이스틱: 이번에 rb를 누른 순간이다. 누르고 있는 동안에는 false이다
};

// 이번 step에 정책에 줄 명령을 고른다.
//   1. 조이스틱에 실제 입력이 있으면(스틱을 밀었거나 킥 버튼을 눌렀으면) 조이스틱
//   2. 아니면 최근에 온 BT 토픽
//   3. 둘 다 아니면 0 0 0 (제자리에 선다)
// 스틱이 가운데이고 버튼을 안 누른 조이스틱은 꺼진 조이스틱과 결과가 같다.
class CommandSource {
 public:
  explicit CommandSource(const CommandSettings& settings) : settings_(settings) {}

  // yaw: 지금 몸의 방향(rad). 조이스틱 킥의 방향을 기억하는 데 쓴다.
  MotionCommand choose(const Joystick& joystick, const TopicInput& topics, float yaw, double now);

  // 일어나기 신호. 매 제어 주기에 한 번 부른다(rb를 누른 순간을 알아내려면 계속 봐야 한다).
  // 조이스틱이 연결된 채 rb가 떼어져 있는 것을 본 뒤에 눌려야 "누른 순간"이다. 눌린 채로 연결된 것은 아니다.
  GetUpSignal getUpSignal(const Joystick& joystick, const TopicInput& topics, double now);

  // 정책을 새로 켤 때 부른다. 그 전에 누르고 있던 킥 버튼과 그때의 방향은 잊는다.
  void reset() {
    kick_was_pressed_ = false;
    source_ = Source::kNone;
  }

  enum class Source { kNone, kJoystick, kTopic };
  Source source() const { return source_; }  // 방금 choose()가 고른 쪽

 private:
  CommandSettings settings_;
  Source source_ = Source::kNone;
  bool kick_was_pressed_ = false;
  bool rb_released_ = false;  // 직전에 볼 때 조이스틱이 연결돼 있었고 rb가 떼어져 있었다
  float kick_direction_ = 0;  // 킥 버튼을 누른 순간에 정한 찰 방향. 몸이 돌아도 바뀌지 않게 yaw를 더해 둔다
};
