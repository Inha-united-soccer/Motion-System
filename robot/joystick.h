#pragma once
#include <functional>
#include <memory>
#include <string>

#include "common/types.h"

// 조이스틱 신호를 받는다. 신호는 펌웨어가 보내므로, 조이스틱을 나중에 켜도 그때부터 들어온다.
class JoystickListener {
 public:
  // 신호가 올 때마다 SDK의 수신 스레드에서 불린다. 조이스틱이 빠지면 connected가 false인 값이 온다.
  using Handler = std::function<void(const Joystick&)>;

  JoystickListener(const std::string& topic, Handler handler);
  ~JoystickListener();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
