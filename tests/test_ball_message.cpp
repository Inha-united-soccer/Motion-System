#include <cstdint>
#include <cstring>
#include <string>
#include <vector>
#include "robot/ball_message.h"
#include "check.h"
// ROS 2가 보내는 것과 같은 바이트를 만든다: 머리 4바이트 + sec + nanosec + 문자열(frame_id) + 8바이트 경계 + double 세 개
static std::vector<unsigned char> message(const std::string& frame, double x, double y, double confidence, bool little = true) {
  std::vector<unsigned char> bytes = {0x00, static_cast<unsigned char>(little ? 0x01 : 0x00), 0x00, 0x00};
  const auto put = [&](const void* value, std::size_t size) {
    const auto* p = static_cast<const unsigned char*>(value);
    for (std::size_t i = 0; i < size; ++i) bytes.push_back(little ? p[i] : p[size - 1 - i]);  // 이 시험은 little-endian 컴퓨터에서 돈다
  };
  const int32_t sec = 12; const uint32_t nanosec = 34, length = static_cast<uint32_t>(frame.size() + 1);
  put(&sec, 4); put(&nanosec, 4); put(&length, 4);
  for (char c : frame) bytes.push_back(static_cast<unsigned char>(c));
  bytes.push_back(0);
  while ((bytes.size() - 4) % 8 != 0) bytes.push_back(0);
  put(&x, 8); put(&y, 8); put(&confidence, 8);
  return bytes;
}
int main() {
  BallMessage b;
  for (const char* frame : {"", "cam", "camera", "base_link"}) {  // 문자열 길이에 따라 건너뛰는 칸이 다르다
    const auto bytes = message(frame, 1.25, -0.5, 0.875);
    CHECK(parseBallMessage(bytes.data(), bytes.size(), &b) && b.x == 1.25 && b.y == -0.5 && b.confidence == 0.875);
  }
  { const auto bytes = message("cam", 2.0, 3.0, 1.0, false);                                  // big-endian
    CHECK(parseBallMessage(bytes.data(), bytes.size(), &b) && b.x == 2.0 && b.y == 3.0 && b.confidence == 1.0); }
  { auto bytes = message("cam", 1, 2, 3); bytes.pop_back();                                   // 끝이 잘렸다
    CHECK(!parseBallMessage(bytes.data(), bytes.size(), &b)); }
  { auto bytes = message("cam", 1, 2, 3); const uint32_t huge = 0x7fffffff; std::memcpy(&bytes[12], &huge, 4);
    CHECK(!parseBallMessage(bytes.data(), bytes.size(), &b)); }                               // 문자열 길이가 말이 안 된다
  CHECK(!parseBallMessage(nullptr, 0, &b));
  { const unsigned char three[] = {0, 1, 0}; CHECK(!parseBallMessage(three, 3, &b)); }
}
