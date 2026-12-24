#pragma once
#include <cstdint>
#include <istream>
#include <optional>
#include <string>

struct Rgb {
  uint8_t r, g, b;
};

// config/motion.cfg의 값. 파일에 없는 항목은 아래 기본값을 쓴다.
struct Config {
  std::string button_topic = "rt/button_event", network = "127.0.0.1";
  double hold_s = 2.0, prepare_time_s = 2.0;
  float upright_deg = 15, upright_gyro_dps = 15, gain_scale = 1.0;
  Rgb led_limp{255, 180, 0}, led_prepare{255, 0, 255}, led_policy{0, 255, 0};
};

// "이름 값"을 한 줄씩 읽는다. # 뒤는 설명이다. 잘못된 줄이 있으면 error에 이유를 쓰고 nullopt.
std::optional<Config> parseConfig(std::istream& in, std::string* error);
