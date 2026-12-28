#include "robot/ball_message.h"

#include <cstdint>
#include <cstring>

namespace {

// 바이트를 앞에서부터 읽어 나간다. 범위를 넘으면 ok가 false가 된다.
struct Reader {
  const unsigned char* data;
  std::size_t length, pos;
  bool swap;  // 보낸 쪽과 이 컴퓨터의 바이트 순서가 다르다
  bool ok = true;

  template <typename T>
  T read() {
    T value{};
    if (!ok || length - pos < sizeof(T)) {
      ok = false;
      return value;
    }
    unsigned char bytes[sizeof(T)];
    for (std::size_t i = 0; i < sizeof(T); ++i) bytes[i] = data[pos + (swap ? sizeof(T) - 1 - i : i)];
    std::memcpy(&value, bytes, sizeof(T));
    pos += sizeof(T);
    return value;
  }
};

bool hostIsLittleEndian() {
  const uint16_t one = 1;
  unsigned char first;
  std::memcpy(&first, &one, 1);
  return first == 1;
}

}  // namespace

bool parseBallMessage(const unsigned char* data, std::size_t length, BallMessage* ball) {
  constexpr std::size_t kHeader = 4;  // 경계(4, 8바이트)는 이 머리 뒤부터 센다
  if (!data || length < kHeader) return false;
  const bool little = (data[1] & 1) != 0;
  Reader in{data, length, kHeader, little != hostIsLittleEndian()};

  in.read<int32_t>();   // sec
  in.read<uint32_t>();  // nanosec
  const uint32_t text = in.read<uint32_t>();  // frame_id의 길이 (끝의 0 포함)
  if (!in.ok || text > length - in.pos) return false;
  in.pos += text;
  in.pos = kHeader + (in.pos - kHeader + 7) / 8 * 8;  // double은 8바이트 경계에서 시작한다
  if (in.pos > length) return false;

  BallMessage result;
  result.x = in.read<double>();
  result.y = in.read<double>();
  result.confidence = in.read<double>();
  if (!in.ok) return false;
  *ball = result;
  return true;
}
