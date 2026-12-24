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
  if (name == "gain_scale") return readNumber(in, 0.f, 1.f, &c->gain_scale);
  if (name == "led_limp") return readColor(in, &c->led_limp);
  if (name == "led_prepare") return readColor(in, &c->led_prepare);
  if (name == "led_policy") return readColor(in, &c->led_policy);
  return false;
}

}  // namespace

std::optional<Config> parseConfig(std::istream& in, std::string* error) {
  Config config;
  std::string line;
  for (int number = 1; std::getline(in, line); ++number) {
    std::istringstream words(line.substr(0, line.find('#')));
    std::string name, extra;
    if (!(words >> name)) continue;
    if (!readValue(name, words, &config) || (words >> extra)) {
      *error = std::to_string(number) + "번째 줄의 이름이나 값이 잘못됐습니다: " + line;
      return std::nullopt;
    }
  }
  return config;
}

Config loadConfig() {
  std::ifstream file("config/motion.cfg");
  std::string error = "config/motion.cfg를 열 수 없습니다. motion_system 폴더에서 실행하세요.";
  if (file) {
    if (auto config = parseConfig(file, &error)) return *config;
    error = "config/motion.cfg의 " + error;
  }
  logLine("%s", error.c_str());
  std::exit(1);
}
