#pragma once
#include <optional>

#include "motion/fall.h"
#include "motion/getup.h"
#include "motion/motion_state.h"
#include "motion/pose_file.h"
#include "motion/prepare.h"

// 지금 상태에서 관절에 보낼 명령을 만든다.
//   비상, 힘 없음 → 힘 없음 명령 (kp=0)
//   준비 자세     → 들어온 순간의 각도에서 준비 자세까지 천천히 옮긴 뒤 유지. 몸통이 기울면 힘을 줄인다
//                   (정책 실행에서 왔으면 측정한 각도가 아니라 마지막으로 보낸 목표에서 출발한다)
//   정책 실행     → 먼저 정책의 기본 자세로 옮기고, 그 뒤에는 정책이 낸 목표를 다음 목표가 올 때까지 유지
//                   (일어나기에서 왔으면 기본 자세로 옮기지 않고, 들어온 순간부터 정책이 낸 목표를 보낸다)
//   넘어짐        → 팔·다리는 힘 없음, 머리는 바닥에서 먼 쪽으로
//   넘어져 누움   → 힘 없음 명령
//   일어나기      → 일어나기 정책(GetUp)이 내는 명령
class Commander {
 public:
  // 준비 자세로 갈 때 쓸 값을 정한다. 값이 없으면(nullopt) 준비 자세에서도 힘을 주지 않는다.
  void setPrepare(const std::optional<PrepareSettings>& settings) { settings_ = settings; }
  bool prepareReady() const { return settings_.has_value(); }

  // 일어나기 상태에서 명령을 받아 올 곳. 정해 주지 않으면 일어나기 상태에서도 힘을 주지 않는다.
  void setGetUp(const GetUp* getup) { getup_ = getup; }

  // 정책 실행에 들어온 뒤 정책의 기본 자세로 옮기는 시간(초).
  void setPolicyBlend(double seconds) { policy_blend_s_ = seconds; }

  void enter(MotionState state, const JointArray& measured, double now);  // 상태가 바뀐 순간에 한 번 부른다

  // 정책 실행 상태이고 기본 자세로 옮기기가 끝났다. 이때부터 정책을 돌린다. 일어나기에서 왔으면 들어온 순간부터이다.
  bool policyRunning(double now) const;
  // 정책이 새 목표를 낼 때마다(50 Hz) 부른다. 다음 목표가 올 때까지 이 값을 그대로 보낸다.
  void setPolicyTarget(const JointCommand& target) { policy_target_ = target; }

  // 매번 보낼 명령. roll, pitch는 몸통의 기울기(rad)이다.
  JointCommand command(const JointArray& measured, float roll, float pitch, double now);

 private:
  MotionState state_ = MotionState::kEmergency;
  std::optional<PrepareSettings> settings_;
  PrepareMotion prepare_;
  FallMotion fall_;
  const GetUp* getup_ = nullptr;

  double policy_blend_s_ = 1.0;
  double policy_since_ = 0;      // 정책 실행에 들어온 시각
  JointArray policy_from_{};     // 그때의 관절 각도
  JointCommand policy_target_;   // 정책이 마지막으로 낸 목표. 아직 없으면 기본 자세
  JointCommand sent_;            // 정책 실행 상태에서 마지막으로 보낸 명령
  bool sent_valid_ = false;
};
