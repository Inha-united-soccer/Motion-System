#pragma once
#include <cstddef>

// INHA-Player의 공 토픽 한 개. vision_interface/msg/Ball과 같다.
struct BallMessage {
  double x = 0, y = 0;    // 로봇 기준 공 위치 (m). x는 앞, y는 왼쪽
  double confidence = 0;  // 0~1
};

// ROS 2가 보낸 바이트(CDR)에서 공을 읽는다. Booster SDK에 이 형식이 없어서 직접 읽는다.
// 바이트의 순서: 머리 4바이트 → sec, nanosec → 문자열 frame_id → 8바이트 경계까지 건너뜀 → x, y, confidence (double)
// 길이가 모자라면 false를 돌려준다.
bool parseBallMessage(const unsigned char* data, std::size_t length, BallMessage* ball);
