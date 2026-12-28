#pragma once
#include "common/types.h"

// 넘어짐. B-Human과 같은 방식이다.
//   판단: 앞뒤나 좌우 기울기가 45°를 넘으면 넘어지는 중이다.
//   동작: 팔·다리는 힘을 빼고, 머리는 바닥에서 먼 쪽으로 든다.

// 넘어졌는지 본다. 기울기가 angle을 넘은 채로 confirm_s가 지나면 넘어진 것이다.
// 한 번 튄 값에 속지 않으려고 시간을 둔다. confirm_s가 0이면 넘는 순간 바로이다.
class FallDetector {
 public:
  FallDetector(float angle_rad, double confirm_s) : angle_(angle_rad), confirm_s_(confirm_s) {}

  bool update(float roll, float pitch, double now);  // 숫자가 아닌 값은 "넘지 않음"으로 본다
  void reset();

 private:
  float angle_;
  double confirm_s_;
  bool over_ = false;     // 지금 기울기가 angle을 넘어 있다
  double over_since_ = 0;
};

// 넘어지는 동안의 관절 명령.
//   팔·다리: 힘 없음 (kp=0, 감쇠만)
//   머리: 앞으로 넘어지면 뒤로 젖히고, 뒤로 넘어지면 숙인다. 많이 기울수록 더 든다 (15°에서 0°, 60°부터 20°).
//         머리가 어딘가에 눌려도 세게 밀지 않도록 천천히(60°/s), 측정 각도에서 2° 안으로만 움직이고, 힘도 기울수록 줄인다.
class FallMotion {
 public:
  void start(const JointArray& measured, double now);  // 넘어짐 상태에 들어올 때
  // roll, pitch: 몸통 기울기(rad). pitch는 앞으로 기울면 +이다.
  JointCommand command(const JointArray& measured, float roll, float pitch, double now);

 private:
  float head_yaw_ = 0, head_pitch_ = 0;  // 직전에 보낸 머리 각도
  double last_ = 0;
};
