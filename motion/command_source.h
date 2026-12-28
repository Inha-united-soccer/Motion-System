#pragma once
#include <string>

#include "common/types.h"

struct CommandSettings {
  float deadzone = 0.1f;        // 스틱을 이보다 적게 밀면 0으로 본다
  float kick_deadzone = 0.3f;   // 킥 버튼을 누를 때 오른쪽 스틱을 이보다 적게 밀었으면 앞으로 찬다
  float max_x = 1, max_y = 1, max_theta = 1;  // 스틱을 끝까지 밀었을 때의 목표 (m, m, rad)
  std::string kick_button = "lb";             // lb, rb, lt, rt
  double timeout_s = 0.5;       // 토픽이 이만큼(초) 안 오면 없는 것으로 본다
};

// 토픽으로 마지막에 받은 값과 받은 시각(초). 받은 적이 없으면 시각이 -1이다.
// 걷기와 킥은 한 토픽으로 온다. goal_kick이 켜져 있으면 goal_theta가 찰 방향이고 goal_x, goal_y는 쓰지 않는다.
struct TopicInput {
  float goal_x = 0, goal_y = 0, goal_theta = 0;
  bool goal_kick = false;
  double goal_time = -1;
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
  float kick_direction_ = 0;  // 킥 버튼을 누른 순간에 정한 찰 방향. 몸이 돌아도 바뀌지 않게 yaw를 더해 둔다
};
