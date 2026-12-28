#include "robot/topics.h"

#include <cmath>
#include <cstdint>
#include <string>
#include <utility>

#include <booster/idl/geometry_msgs/Vector3.h>
#include <booster/robot/channel/channel_subscriber.hpp>

#include "robot/ball_message.h"

namespace vision_interface {
namespace msg {

// INHA-Player의 vision_interface/msg/Ball. Booster SDK에 없는 형식이라 여기에 직접 쓴다.
// SDK의 다른 형식(예: geometry_msgs/Point.h)과 같은 모양이다. 받기만 하고 보내지는 않는다.
class Ball : public booster_eprosima::fastdds::dds::TopicDataType {
 public:
  using Payload = booster_eprosima::fastrtps::rtps::SerializedPayload_t;
  using Representation = booster_eprosima::fastdds::dds::DataRepresentationId_t;
  static constexpr uint32_t kMaxSize = 512;  // 한 개의 가장 큰 크기(바이트). frame_id가 길어도 넉넉하다

  Ball() {
    setName("vision_interface::msg::dds_::Ball_");  // ROS 2가 DDS에 쓰는 형식 이름
    m_typeSize = kMaxSize;
    m_isGetKeyDefined = false;
  }
  Ball(const Ball& other) : Ball() { value = other.value; }
  Ball& operator=(const Ball& other) {
    value = other.value;
    return *this;
  }
  ~Ball() override = default;

  bool serialize(void*, Payload*) override { return false; }
  bool serialize(void*, Payload*, Representation) override { return false; }
  bool deserialize(Payload* payload, void* data) override {
    return parseBallMessage(payload->data, payload->length, &static_cast<Ball*>(data)->value);
  }
  std::function<uint32_t()> getSerializedSizeProvider(void*) override {
    return [] { return kMaxSize; };
  }
  std::function<uint32_t()> getSerializedSizeProvider(void*, Representation) override {
    return [] { return kMaxSize; };
  }
  void* createData() override { return new Ball(); }
  void deleteData(void* data) override { delete static_cast<Ball*>(data); }
  bool getKey(void*, booster_eprosima::fastrtps::rtps::InstanceHandle_t*, bool = false) override { return false; }
  bool is_bounded() const override { return false; }
  bool is_plain() const override { return false; }
  bool is_plain(Representation) const override { return false; }
  bool construct_sample(void*) const override { return false; }

  BallMessage value;
};

}  // namespace msg
}  // namespace vision_interface

namespace {

using geometry_msgs::msg::Vector3;
using vision_interface::msg::Ball;
using VectorHandler = std::function<void(float, float, float)>;

bool finite(double a, double b, double c) { return std::isfinite(a) && std::isfinite(b) && std::isfinite(c); }

// 토픽 하나를 받는다. handler가 비어 있으면 열지 않는다.
template <typename Message, typename Read>
std::unique_ptr<booster::robot::ChannelSubscriber<Message>> listen(const std::string& topic, bool wanted, Read read) {
  if (!wanted) return nullptr;
  auto subscriber = std::make_unique<booster::robot::ChannelSubscriber<Message>>(
      ddsTopicName(topic), [read](const void* data) { read(*static_cast<const Message*>(data)); });
  subscriber->InitChannel();
  return subscriber;
}

std::unique_ptr<booster::robot::ChannelSubscriber<Vector3>> listenVector(const std::string& topic, VectorHandler handler) {
  return listen<Vector3>(topic, static_cast<bool>(handler), [handler](const Vector3& m) {
    if (finite(m.x(), m.y(), m.z()))
      handler(static_cast<float>(m.x()), static_cast<float>(m.y()), static_cast<float>(m.z()));
  });
}

}  // namespace

struct TopicListener::Impl {
  Impl(const TopicNames& names, Handlers h)
      : ball(listen<Ball>(names.ball, static_cast<bool>(h.ball),
                          [handler = h.ball](const Ball& m) {
                            const BallMessage& b = m.value;
                            if (finite(b.x, b.y, b.confidence))
                              handler(static_cast<float>(b.x), static_cast<float>(b.y), static_cast<float>(b.confidence));
                          })),
        goal(listenVector(names.goal, h.goal)),
        kick(listenVector(names.kick, h.kick)),
        head(listenVector(names.head, h.head)) {}

  std::unique_ptr<booster::robot::ChannelSubscriber<Ball>> ball;
  std::unique_ptr<booster::robot::ChannelSubscriber<Vector3>> goal, kick, head;
};

TopicListener::TopicListener(const TopicNames& names, Handlers handlers)
    : impl_(std::make_unique<Impl>(names, std::move(handlers))) {}
TopicListener::~TopicListener() = default;
