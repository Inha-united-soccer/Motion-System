#include "robot/topics.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>

#include <booster/idl/geometry_msgs/Vector3.h>
#include <booster/robot/channel/channel_subscriber.hpp>

#include "robot/ball_message.h"
#include "robot/goal_message.h"

namespace {

// 바이트를 우리가 직접 읽는 형식. Booster SDK에 없는 형식(공)과, SDK의 것에 기대지 않으려는 형식(걷기·킥 명령)에 쓴다.
// SDK의 다른 형식(예: geometry_msgs/Point.h)과 같은 모양이다. 받기만 하고 보내지는 않는다.
//   Kind::Value   읽은 값을 담는 구조체
//   Kind::kName   ROS 2가 DDS에 쓰는 형식 이름
//   Kind::kMaxSize 한 개의 가장 큰 크기(바이트)
//   Kind::parse   바이트에서 값을 읽는 함수
template <typename Kind>
class Incoming : public booster_eprosima::fastdds::dds::TopicDataType {
 public:
  using Payload = booster_eprosima::fastrtps::rtps::SerializedPayload_t;
  using Representation = booster_eprosima::fastdds::dds::DataRepresentationId_t;

  Incoming() {
    setName(Kind::kName);
    m_typeSize = Kind::kMaxSize;
    m_isGetKeyDefined = false;
  }
  Incoming(const Incoming& other) : Incoming() { value = other.value; }
  Incoming& operator=(const Incoming& other) {
    value = other.value;
    return *this;
  }
  ~Incoming() override = default;

  bool serialize(void*, Payload*) override { return false; }
  bool serialize(void*, Payload*, Representation) override { return false; }
  bool deserialize(Payload* payload, void* data) override {
    return Kind::parse(payload->data, payload->length, &static_cast<Incoming*>(data)->value);
  }
  std::function<uint32_t()> getSerializedSizeProvider(void*) override {
    return [] { return Kind::kMaxSize; };
  }
  std::function<uint32_t()> getSerializedSizeProvider(void*, Representation) override {
    return [] { return Kind::kMaxSize; };
  }
  void* createData() override { return new Incoming(); }
  void deleteData(void* data) override { delete static_cast<Incoming*>(data); }
  bool getKey(void*, booster_eprosima::fastrtps::rtps::InstanceHandle_t*, bool = false) override { return false; }
  bool is_bounded() const override { return false; }
  bool is_plain() const override { return false; }
  bool is_plain(Representation) const override { return false; }
  bool construct_sample(void*) const override { return false; }

  typename Kind::Value value;
};

// INHA-Player의 vision_interface/msg/Ball. Booster SDK에 없는 형식이다.
struct BallKind {
  using Value = BallMessage;
  static constexpr const char* kName = "vision_interface::msg::dds_::Ball_";
  static constexpr uint32_t kMaxSize = 512;  // frame_id가 길어도 넉넉하다
  static bool parse(const unsigned char* data, std::size_t length, Value* value) { return parseBallMessage(data, length, value); }
};

// geometry_msgs/msg/Twist에 담겨 오는 걷기·킥 명령.
struct GoalKind {
  using Value = GoalMessage;
  static constexpr const char* kName = "geometry_msgs::msg::dds_::Twist_";
  static constexpr uint32_t kMaxSize = 64;  // 머리 4바이트 + double 6개 = 52바이트
  static bool parse(const unsigned char* data, std::size_t length, Value* value) { return parseGoalMessage(data, length, value); }
};

using geometry_msgs::msg::Vector3;
using Ball = Incoming<BallKind>;
using Goal = Incoming<GoalKind>;

bool finite(double a, double b, double c) { return std::isfinite(a) && std::isfinite(b) && std::isfinite(c); }

// double을 float로 줄인다. float에 담을 수 없게 큰 값은 float의 가장 큰 값으로 둔다(무한대가 되지 않게).
float narrow(double value) {
  constexpr double kMax = std::numeric_limits<float>::max();
  return static_cast<float>(std::clamp(value, -kMax, kMax));
}

// 토픽 하나를 받는다. handler가 비어 있으면 열지 않는다.
template <typename Message, typename Read>
std::unique_ptr<booster::robot::ChannelSubscriber<Message>> listen(const std::string& topic, bool wanted, Read read) {
  if (!wanted) return nullptr;
  auto subscriber = std::make_unique<booster::robot::ChannelSubscriber<Message>>(
      ddsTopicName(topic), [read](const void* data) { read(*static_cast<const Message*>(data)); });
  subscriber->InitChannel();
  return subscriber;
}

}  // namespace

struct TopicListener::Impl {
  Impl(const TopicNames& names, Handlers h)
      : ball(listen<Ball>(names.ball, static_cast<bool>(h.ball),
                          [handler = h.ball](const Ball& m) {
                            const BallMessage& b = m.value;
                            if (finite(b.x, b.y, b.confidence))
                              handler(narrow(b.x), narrow(b.y), narrow(b.confidence));
                          })),
        goal(listen<Goal>(names.goal, static_cast<bool>(h.goal),
                          [handler = h.goal](const Goal& m) {  // 숫자가 아닌 값은 parseGoalMessage가 이미 버렸다
                            const GoalMessage& g = m.value;
                            handler(narrow(g.x), narrow(g.y), narrow(g.theta), g.kick, g.getup);
                          })),
        head(listen<Vector3>(names.head, static_cast<bool>(h.head), [handler = h.head](const Vector3& m) {
          if (finite(m.x(), m.y(), m.z()))
            handler(narrow(m.x()), narrow(m.y()), narrow(m.z()));
        })) {}

  std::unique_ptr<booster::robot::ChannelSubscriber<Ball>> ball;
  std::unique_ptr<booster::robot::ChannelSubscriber<Goal>> goal;
  std::unique_ptr<booster::robot::ChannelSubscriber<Vector3>> head;
};

TopicListener::TopicListener(const TopicNames& names, Handlers handlers)
    : impl_(std::make_unique<Impl>(names, std::move(handlers))) {}
TopicListener::~TopicListener() = default;
