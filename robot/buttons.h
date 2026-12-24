#pragma once
#include <functional>
#include <memory>
#include <string>

// 몸체 버튼(F1, STAND, WALK) 신호를 받는다.
class ButtonListener {
 public:
  // 신호가 올 때마다 SDK의 수신 스레드에서 불린다. 번호의 뜻은 common/types.h의 Button, ButtonEvent에 있다.
  using Handler = std::function<void(int button, int event)>;

  ButtonListener(const std::string& topic, Handler handler);
  ~ButtonListener();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
