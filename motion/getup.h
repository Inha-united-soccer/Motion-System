#pragma once
#include <array>
#include <functional>

#include "common/types.h"

// 넘어진 뒤 일어나는 정책(B-Human의 fast 일어나기, models/K1_fast_standup.onnx).
// 일어나기에 관한 계산은 모두 이 파일 한 쌍에 있다. 걷기의 motion/policy와 같은 방식이다.
// 계산의 순서와 값은 B-Human GetUpEngine.cpp의 fast 방식과 같아야 한다. 느린 정책도 나중에 여기에 더한다.
// 언제 일어나기를 시작하고 언제 걷기로 넘길지는 여기가 아니라 motion/motion_state가 정한다.

constexpr int kGetUpInputs = 72, kGetUpOutputs = 22;  // 출력: 관절 22개
constexpr double kGetUpDt = 0.02;                     // 정책은 50 Hz로 돈다

// 정책을 한 번 돌리는 데 필요한 것.
struct GetUpInputs {
  JointArray q{}, dq{};         // 관절 각도와 속도 (SDK 순서 22개)
  float roll = 0, pitch = 0;    // 몸통 기울기 (rad)
  std::array<float, 3> gyro{};  // 몸통 각속도 (rad/s)
};

// 로봇에서 조정하는 값. config/motion.cfg의 "일어나기" 묶음에서 읽는다. 기본값은 시뮬레이션에서 쓴 값이다.
// 정책에 묶인 값(기준 자세, kp, kd, 최대 토크)은 여기가 아니라 getup.cpp 안에 있다.
struct GetUpSettings {
  float done_tilt_rad = 0.1396f;  // 다 일어남: 기울기가 이보다 작다 (8°)
  float done_gyro = 0.5934f;      // 다 일어남: 각속도의 크기가 이보다 작다 (34°/s)
  float done_leg_rad = 0.4014f;   // 다 일어남: 다리 관절 12개가 기준 자세에서 이 안에 있다 (23°)
  double done_hold_s = 0.4;       // 위 세 가지가 이만큼 이어져야 한다
  double timeout_s = 3.0;         // 이 안에 다 일어나지 못하면 실패이다
};

class GetUp {
 public:
  // 정책 모델. 입력 72개를 넣으면 출력 22개를 채운다. 실패하면 false.
  // 실제로는 ONNX 파일(robot/onnx_model)이고, 시험에서는 가짜 모델을 넣는다.
  using Model = std::function<bool(const float* input, float* output)>;
  explicit GetUp(Model model, const GetUpSettings& settings = {});

  // 새 시도를 시작한다. 기억한 것(앞 출력, 목표, 시계, 결과)을 모두 지운다.
  void start();

  // 20 ms마다 한 번 부른다. 새 목표를 정한다. 모델이 실패하거나 숫자가 아닌 값이 있으면 false이고 실패가 된다.
  bool step(const GetUpInputs& in);

  // 매 제어 주기(500 Hz)에 보낼 명령. measured는 방금 잰 관절 각도이다.
  // 첫 step 전에는 측정각을 그대로 보낸다(힘 0, 감쇠만).
  JointCommand command(const JointArray& measured) const;

  bool done() const { return done_; }      // 다 일어나 안정됐다. 이때 걷기 정책으로 넘긴다
  bool failed() const { return failed_; }  // 시간 안에 못 일어났거나 계산이 실패했다

  // 마지막 step에서 "다 일어남"을 판단할 때 본 값. 실패했을 때 무엇이 모자랐는지 로그에 남기는 데 쓴다.
  float lastTilt() const { return last_tilt_; }          // 기울기 (rad)
  float lastGyro() const { return last_gyro_; }          // 각속도의 크기 (rad/s)
  float lastLegError() const { return last_leg_; }       // 다리 관절이 기준 자세에서 가장 많이 벗어난 정도 (rad)

 private:
  Model model_;
  GetUpSettings settings_;
  std::array<float, kGetUpInputs> input_{};
  std::array<float, kGetUpOutputs> output_{};
  JointArray last_action_{};  // 직전에 정책이 낸 출력 (±3으로 자른 값)
  JointArray target_{};       // 관절 목표 = 그때의 관절각 + 출력
  bool has_target_ = false;
  bool done_ = false, failed_ = false;
  int steps_ = 0;       // start() 뒤 step을 부른 횟수
  int good_steps_ = 0;  // "다 일어남" 조건이 이어진 횟수
  float last_tilt_ = 0, last_gyro_ = 0, last_leg_ = 0;
};
