#pragma once
#include <istream>
#include <optional>
#include <string>

#include "common/types.h"

// 준비 자세 파일을 읽는다. 한 줄에 "관절이름 각도(도) kp kd"이고 # 뒤는 설명이다.
// 관절 22개가 한 번씩 모두 있어야 하고, 각도는 그 관절이 움직일 수 있는 범위 안이어야 한다.
// 잘못된 곳이 있으면 error에 이유를 쓰고 nullopt를 준다. 결과의 각도는 rad이다.
std::optional<JointCommand> parsePreparePose(std::istream& in, std::string* error);

// 준비 자세로 갈 때 쓰는 값 전부.
struct PrepareSettings {
  JointCommand pose;        // 목표 각도(rad)와 kp, kd
  double duration_s = 2.0;  // 자세까지 움직이는 시간
  float gain_scale = 1.0f;  // kp에 곱하는 값 (0~1)
};

// <config_dir>/prepare_pose.txt와 <config_dir>/motion.cfg를 읽는다.
// 하나라도 잘못됐으면 error에 이유를 쓰고 nullopt를 준다.
std::optional<PrepareSettings> loadPrepareSettings(const std::string& config_dir, std::string* error);
