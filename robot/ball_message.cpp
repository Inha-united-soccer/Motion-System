#include "robot/ball_message.h"

#include <cstdint>

#include "robot/cdr_reader.h"

bool parseBallMessage(const unsigned char* data, std::size_t length, BallMessage* ball) {
  CdrReader in(data, length);
  if (!in.ok) return false;

  in.read<int32_t>();   // sec
  in.read<uint32_t>();  // nanosec
  const uint32_t text = in.read<uint32_t>();  // frame_id의 길이 (끝의 0 포함)
  if (!in.ok || text > length - in.pos) return false;
  in.pos += text;
  in.pos = CdrReader::kHeader + (in.pos - CdrReader::kHeader + 7) / 8 * 8;  // double은 8바이트 경계에서 시작한다
  if (in.pos > length) return false;

  BallMessage result;
  result.x = in.read<double>();
  result.y = in.read<double>();
  result.confidence = in.read<double>();
  if (!in.ok) return false;
  *ball = result;
  return true;
}
