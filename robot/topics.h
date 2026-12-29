#pragma once
#include <functional>
#include <memory>

#include "common/config.h"

// ROS 2 토픽(공, 걷기·킥 명령, 머리)을 Booster SDK로 받는다. ROS는 쓰지 않는다.
// Booster SDK의 통신(DDS)이 ROS 2 토픽과 같은 방식이라 이름 앞에 "rt"만 붙이면 받을 수 있다.
class TopicListener {
 public:
  // 모두 SDK의 수신 스레드에서 불린다. 숫자가 아닌 값이 든 토픽은 버린다. 비어 있는 handler는 받지 않는다.
  struct Handlers {
    std::function<void(float x, float y, float confidence)> ball;    // vision_interface/msg/Ball
    // geometry_msgs/msg/Twist. 걷기와 킥, 일어나기 허락 (robot/goal_message.h)
    std::function<void(float x, float y, float theta, bool kick, bool getup)> goal;
    std::function<void(float x, float y, float z)> head;              // geometry_msgs/msg/Vector3. y = pitch, z = yaw
  };

  TopicListener(const TopicNames& names, Handlers handlers);
  ~TopicListener();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
