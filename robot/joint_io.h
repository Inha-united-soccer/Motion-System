#pragma once
#include <functional>
#include <memory>

#include "common/types.h"

// 로봇이 알려 주는 지금 상태.
struct JointState {
  JointArray q{};               // 관절 각도 (rad)
  JointArray dq{};              // 관절 속도 (rad/s)
  float roll = 0, pitch = 0;    // 몸통 기울기 (rad)
  float yaw = 0;                // 몸통 방향 (rad)
  std::array<float, 3> gyro{};  // 몸통 각속도 (rad/s)
};

// 관절 상태(rt/low_state)를 받는다.
class JointStateListener {
 public:
  // 상태가 올 때마다 SDK의 수신 스레드에서 불린다.
  // 관절이 22개가 아니거나 숫자가 아닌 값이 있으면 nullptr를 준다.
  using Handler = std::function<void(const JointState*)>;

  explicit JointStateListener(Handler handler);
  ~JointStateListener();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// 관절 명령(rt/joint_ctrl)을 보낸다. 로봇이 CUSTOM 모드일 때만 관절에 적용된다.
class JointCommandSender {
 public:
  JointCommandSender();
  ~JointCommandSender();

  void send(const JointCommand& command);  // 한 스레드에서만 부른다

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// rt/joint_ctrl에 나오는 관절 명령을 지켜본다. 어느 프로그램이 보낸 것이든 본다.
class JointCommandListener {
 public:
  // 명령이 올 때마다 SDK의 수신 스레드에서 불린다. limp: 관절 22개의 kp가 모두 0
  using Handler = std::function<void(bool limp)>;

  explicit JointCommandListener(Handler handler);
  ~JointCommandListener();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
