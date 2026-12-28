#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>

// ROS 2가 보낸 바이트(CDR)를 앞에서부터 읽어 나간다. Booster SDK에 없는 형식을 직접 읽을 때 쓴다.
// 맨 앞 4바이트는 머리이고, 둘째 바이트의 마지막 비트가 바이트 순서를 알려 준다. 범위를 넘으면 ok가 false가 된다.
struct CdrReader {
  static constexpr std::size_t kHeader = 4;  // 경계(4, 8바이트)는 이 머리 뒤부터 센다

  CdrReader(const unsigned char* bytes, std::size_t size) : data(bytes), length(size), pos(kHeader) {
    ok = bytes && size >= kHeader;
    if (!ok) return;
    const uint16_t one = 1;
    unsigned char first;
    std::memcpy(&first, &one, 1);
    const bool host_little = first == 1, sender_little = (bytes[1] & 1) != 0;
    swap = host_little != sender_little;
  }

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

  const unsigned char* data;
  std::size_t length, pos;
  bool swap = false;  // 보낸 쪽과 이 컴퓨터의 바이트 순서가 다르다
  bool ok = true;
};
