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
  Rgb led_limp{255, 180, 0}, led_prepare{255, 0, 255}, led_policy{0, 255, 0};  // 넘어짐은 led_limp 색을 쓴다

  // 정책 실행 (3단계)
  std::string policy_file = "models/walk_kick.onnx";
  double policy_blend_s = 1.0;     // WALK를 누른 뒤 정책의 기본 자세로 옮기는 시간(초)
  double command_timeout_s = 0.5;  // 목표·킥 토픽이 이만큼(초) 안 오면 없는 것으로 본다
  double head_timeout_s = 2.0;     // 머리 토픽이 이만큼(초) 안 오면 없는 것으로 본다
  std::string joy_kick_button = "lb";  // lb, lt, rt. rb는 일어나기 신호이다
  float joy_deadzone = 0.1f, joy_kick_deadzone = 0.3f;
  float joy_max_x = 1, joy_max_y = 1, joy_max_theta = 1;  // 스틱을 끝까지 밀었을 때의 목표 (m, m, rad)
  float fall_angle_deg = 45;                               // 정책 실행이나 준비 자세에서 이보다 기울면 넘어진 것이다
  double fall_confirm_s = 0.02, fall_hold_s = 2.0;

  // 넘어진 뒤 일어나기. 로봇에서 조정하는 값만 여기에 둔다. 정책에 묶인 값(기준 자세, kp, kd, 최대 토크)은 motion/getup.cpp에 있다.
  std::string getup_file = "models/K1_fast_standup.onnx";  // 일어나기 정책 파일. 입력 (1, 72), 출력 (1, 22)
  int getup_max_tries = 3;          // 이만큼 실패하면 힘 없음으로 간다
  float getup_still_gyro_dps = 15;  // 일어나기 시작: 각속도 세 축이 이보다 작아야 "멈춰 있다"고 본다 (도/초)
  double getup_still_s = 0.5;       // 일어나기 시작: 누워서 멈춘 것이 이만큼 이어져야 한다 (초)
  double getup_timeout_s = 3.0;     // 이 안에 다 일어나지 못하면 실패이다
  float getup_done_tilt_deg = 8;    // 다 일어남: 기울기가 이보다 작다 (도)
  float getup_done_gyro_dps = 34;   // 다 일어남: 각속도의 크기가 이보다 작다 (도/초)
  float getup_done_leg_deg = 23;    // 다 일어남: 다리 관절이 기준 자세에서 이 안에 있다 (도)
  double getup_done_hold_s = 0.4;   // 다 일어남: 위 세 가지가 이어져야 하는 시간 (초)
  double fallen_upright_s = 1.0;    // 넘어져 누운 뒤 몸이 이만큼 서 있으면 힘 없음으로 간다 (초)
};

// config/topics.cfg의 값. "/"로 시작하면 ROS 2 토픽 이름, "rt/"로 시작하면 DDS 이름이다.
struct TopicNames {
  std::string ball = "/booster_vision/ball", goal = "/motion_system/goal", head = "/motion_system/head",
              joystick = "rt/remote_controller_state";
};

// "이름 값"을 한 줄씩 읽는다. # 뒤는 설명이다. 잘못된 줄이 있으면 error에 이유를 쓰고 nullopt.
std::optional<Config> parseConfig(std::istream& in, std::string* error);

// 지금 폴더의 config/motion.cfg를 읽는다. 잘못됐으면 이유를 출력하고 프로그램을 끝낸다.
Config loadConfig();

// 형식은 motion.cfg와 같다. 이름은 ball_topic, goal_topic, head_topic, joystick_topic이다.
std::optional<TopicNames> parseTopicNames(std::istream& in, std::string* error);

// 지금 폴더의 config/topics.cfg를 읽는다. 잘못됐으면 이유를 출력하고 프로그램을 끝낸다.
TopicNames loadTopicNames();

// Booster SDK(DDS)에서 쓰는 이름으로 바꾼다. "/a/b" → "rt/a/b". "rt/"로 시작하면 그대로이다.
std::string ddsTopicName(const std::string& name);
