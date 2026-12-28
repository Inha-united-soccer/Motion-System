#pragma once
#include <optional>

#include "motion/motion_state.h"
#include "motion/pose_file.h"
#include "motion/prepare.h"

// 지금 상태에서 관절에 보낼 명령을 만든다.
//   비상, 힘 없음 → 힘 없음 명령 (kp=0)
//   준비 자세     → 들어온 순간의 각도에서 준비 자세까지 천천히 옮긴 뒤 유지. 몸통이 기울면 힘을 줄인다
class Commander {
 public:
  // 준비 자세로 갈 때 쓸 값을 정한다. 값이 없으면(nullopt) 준비 자세에서도 힘을 주지 않는다.
  void setPrepare(const std::optional<PrepareSettings>& settings) { settings_ = settings; }
  bool prepareReady() const { return settings_.has_value(); }

  void enter(MotionState state, const JointArray& measured, double now);  // 상태가 바뀐 순간에 한 번 부른다
  // 매번 보낼 명령. tilt는 몸통이 기울어진 정도(rad)이다.
  JointCommand command(const JointArray& measured, float tilt, double now) const;

 private:
  std::optional<PrepareSettings> settings_;
  PrepareMotion prepare_;
  bool preparing_ = false;  // 준비 자세 명령을 내는 중
};
