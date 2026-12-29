#include "common/config.h"

#include <cstdlib>
#include <fstream>
#include <sstream>

#include "common/log.h"

namespace {

template <typename T>
bool readNumber(std::istream& in, T min, T max, T* value) {
  T v;
  if (!(in >> v) || !(v >= min && v <= max)) return false;
  *value = v;
  return true;
}

bool readColor(std::istream& in, Rgb* color) {
  int r, g, b;
  if (!readNumber(in, 0, 255, &r) || !readNumber(in, 0, 255, &g) || !readNumber(in, 0, 255, &b)) return false;
  *color = {static_cast<uint8_t>(r), static_cast<uint8_t>(g), static_cast<uint8_t>(b)};
  return true;
}

bool readValue(const std::string& name, std::istream& in, Config* c) {
  if (name == "button_topic") return static_cast<bool>(in >> c->button_topic);
  if (name == "network") return static_cast<bool>(in >> c->network);
  if (name == "hold_s") return readNumber(in, 0.5, 10.0, &c->hold_s);
  if (name == "prepare_time_s") return readNumber(in, 0.5, 10.0, &c->prepare_time_s);
  if (name == "upright_deg") return readNumber(in, 0.f, 45.f, &c->upright_deg);
  if (name == "upright_gyro_dps") return readNumber(in, 0.f, 90.f, &c->upright_gyro_dps);
  if (name == "led_limp") return readColor(in, &c->led_limp);
  if (name == "led_prepare") return readColor(in, &c->led_prepare);
  if (name == "led_policy") return readColor(in, &c->led_policy);
  if (name == "policy_file") return static_cast<bool>(in >> c->policy_file);
  if (name == "policy_blend_s") return readNumber(in, 0.2, 5.0, &c->policy_blend_s);
  if (name == "command_timeout_s") return readNumber(in, 0.1, 5.0, &c->command_timeout_s);
  if (name == "head_timeout_s") return readNumber(in, 0.1, 10.0, &c->head_timeout_s);
  if (name == "joy_kick_button") {
    std::string button;
    // rb는 일어나기 신호라 킥 버튼으로 쓸 수 없다 (motion/command_source의 getUpSignal).
    if (!(in >> button) || (button != "lb" && button != "lt" && button != "rt")) return false;
    c->joy_kick_button = button;
    return true;
  }
  if (name == "joy_deadzone") return readNumber(in, 0.f, 0.9f, &c->joy_deadzone);
  if (name == "joy_kick_deadzone") return readNumber(in, 0.f, 0.9f, &c->joy_kick_deadzone);
  if (name == "joy_max_x") return readNumber(in, 0.f, 3.f, &c->joy_max_x);
  if (name == "joy_max_y") return readNumber(in, 0.f, 3.f, &c->joy_max_y);
  if (name == "joy_max_theta") return readNumber(in, 0.f, 3.14f, &c->joy_max_theta);
  if (name == "fall_angle_deg") return readNumber(in, 20.f, 80.f, &c->fall_angle_deg);
  if (name == "fall_confirm_s") return readNumber(in, 0.0, 0.5, &c->fall_confirm_s);
  if (name == "fall_hold_s") return readNumber(in, 0.5, 10.0, &c->fall_hold_s);
  if (name == "getup_file") return static_cast<bool>(in >> c->getup_file);
  if (name == "getup_max_tries") return readNumber(in, 1, 10, &c->getup_max_tries);
  if (name == "getup_still_gyro_dps") return readNumber(in, 1.f, 90.f, &c->getup_still_gyro_dps);
  if (name == "getup_still_s") return readNumber(in, 0.0, 10.0, &c->getup_still_s);
  if (name == "getup_timeout_s") return readNumber(in, 0.5, 10.0, &c->getup_timeout_s);
  if (name == "getup_done_tilt_deg") return readNumber(in, 1.f, 30.f, &c->getup_done_tilt_deg);
  if (name == "getup_done_gyro_dps") return readNumber(in, 1.f, 180.f, &c->getup_done_gyro_dps);
  if (name == "getup_done_leg_deg") return readNumber(in, 1.f, 90.f, &c->getup_done_leg_deg);
  if (name == "getup_done_hold_s") return readNumber(in, 0.1, 5.0, &c->getup_done_hold_s);
  if (name == "fallen_upright_s") return readNumber(in, 0.2, 10.0, &c->fallen_upright_s);
  return false;
}

// 토픽 이름 하나를 읽는다. "/"나 "rt/"로 시작하고 그 뒤에 글자가 있어야 한다.
bool readValue(const std::string& name, std::istream& in, TopicNames* t) {
  std::string* target = name == "ball_topic"       ? &t->ball
                        : name == "goal_topic"     ? &t->goal
                        : name == "head_topic"     ? &t->head
                        : name == "joystick_topic" ? &t->joystick
                                                   : nullptr;
  std::string value;
  if (!target || !(in >> value)) return false;
  const bool ros = value.size() > 1 && value[0] == '/';
  const bool dds = value.size() > 3 && value.compare(0, 3, "rt/") == 0;
  if (!ros && !dds) return false;
  *target = value;
  return true;
}

// "이름 값"을 한 줄씩 읽는다. # 뒤는 설명이다.
template <typename T>
std::optional<T> parseLines(std::istream& in, std::string* error) {
  T result;
  std::string line;
  for (int number = 1; std::getline(in, line); ++number) {
    std::istringstream words(line.substr(0, line.find('#')));
    std::string name, extra;
    if (!(words >> name)) continue;
    if (!readValue(name, words, &result) || (words >> extra)) {
      *error = std::to_string(number) + "번째 줄의 이름이나 값이 잘못됐습니다: " + line;
      return std::nullopt;
    }
  }
  return result;
}

// 지금 폴더의 설정 파일을 읽는다. 잘못됐으면 이유를 출력하고 프로그램을 끝낸다.
template <typename T>
T loadFile(const std::string& path) {
  std::ifstream file(path);
  std::string error = path + "를 열 수 없습니다. motion_system 폴더에서 실행하세요.";
  if (file) {
    if (auto result = parseLines<T>(file, &error)) return *result;
    error = path + "의 " + error;
  }
  logLine("%s", error.c_str());
  std::exit(1);
}

}  // namespace

std::optional<Config> parseConfig(std::istream& in, std::string* error) { return parseLines<Config>(in, error); }
Config loadConfig() { return loadFile<Config>("config/motion.cfg"); }

std::optional<TopicNames> parseTopicNames(std::istream& in, std::string* error) {
  return parseLines<TopicNames>(in, error);
}
TopicNames loadTopicNames() { return loadFile<TopicNames>("config/topics.cfg"); }

std::string ddsTopicName(const std::string& name) { return name.compare(0, 3, "rt/") == 0 ? name : "rt" + name; }
