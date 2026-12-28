#pragma once
#include <istream>
#include <optional>
#include <string>

#include "common/types.h"

// config/motion.cfg의 값. 파일에 없는 항목은 아래 기본값을 쓴다.
struct Config {
  std::string button_topic = "rt/button_event", network = "127.0.0.1";
  double hold_s = 2.0, prepare_time_s = 2.0;
  float upright_deg = 15, upright_gyro_dps = 15;
  float gain_scale = 0.3f;  // 준비 자세의 힘. 설정에 없으면 약하게 시작한다
  Rgb led_limp{255, 180, 0}, led_prepare{255, 0, 255}, led_policy{0, 255, 0};
};

// "이름 값"을 한 줄씩 읽는다. # 뒤는 설명이다. 잘못된 줄이 있으면 error에 이유를 쓰고 nullopt.
std::optional<Config> parseConfig(std::istream& in, std::string* error);

// 지금 폴더의 config/motion.cfg를 읽는다. 잘못됐으면 이유를 출력하고 프로그램을 끝낸다.
Config loadConfig();
