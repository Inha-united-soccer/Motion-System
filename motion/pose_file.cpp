#include "motion/pose_file.h"

#include <cmath>
#include <fstream>
#include <sstream>

#include "common/config.h"
#include "robot/joints.h"

namespace {

constexpr float kToRad = static_cast<float>(M_PI) / 180.f;
constexpr float kMaxKp = 400.f, kMaxKd = 10.f;  // 이보다 큰 값은 오타로 본다
constexpr float kAngleMargin = 1e-4f;           // 범위 끝 값(예: 무릎 0°)이 계산 오차로 걸리지 않게

std::size_t jointIndex(const std::string& name) {
  std::size_t i = 0;
  while (i < kJointCount && name != kJoints[i].name) ++i;
  return i;
}

}  // namespace

std::optional<JointCommand> parsePreparePose(std::istream& in, std::string* error) {
  JointCommand pose;
  std::array<bool, kJointCount> seen{};
  std::string line;
  int number = 0;
  const auto fail = [&](const std::string& reason) {
    *error = std::to_string(number) + "번째 줄: " + reason;
    return std::nullopt;
  };

  while (std::getline(in, line)) {
    ++number;
    std::istringstream words(line.substr(0, line.find('#')));
    std::string name, extra;
    if (!(words >> name)) continue;
    float degrees, kp, kd;
    if (!(words >> degrees >> kp >> kd) || (words >> extra)) return fail("\"관절 각도 kp kd\" 네 개를 적어야 합니다 (" + name + ")");

    const std::size_t i = jointIndex(name);
    if (i == kJointCount) return fail("모르는 관절입니다: " + name);
    if (seen[i]) return fail("두 번 나온 관절입니다: " + name);
    const float q = degrees * kToRad;
    // 비교를 이 방향으로 쓰면 숫자가 아닌 값(nan)도 걸러진다.
    if (!(q >= kJoints[i].min - kAngleMargin && q <= kJoints[i].max + kAngleMargin)) {
      return fail(name + "이(가) 움직일 수 없는 각도입니다");
    }
    if (!(kp >= 0 && kp <= kMaxKp) || !(kd >= 0 && kd <= kMaxKd)) return fail(name + ": kp는 0~400, kd는 0~10이어야 합니다");

    seen[i] = true;
    pose.q[i] = q;
    pose.kp[i] = kp;
    pose.kd[i] = kd;
  }
  for (std::size_t i = 0; i < kJointCount; ++i) {
    if (!seen[i]) {
      *error = std::string("빠진 관절이 있습니다: ") + kJoints[i].name;
      return std::nullopt;
    }
  }
  return pose;
}

std::optional<PrepareSettings> loadPrepareSettings(const std::string& config_dir, std::string* error) {
  const std::string pose_path = config_dir + "/prepare_pose.txt", config_path = config_dir + "/motion.cfg";
  std::string reason;

  std::ifstream pose_file(pose_path);
  if (!pose_file) {
    *error = pose_path + "를 열 수 없습니다";
    return std::nullopt;
  }
  const auto pose = parsePreparePose(pose_file, &reason);
  if (!pose) {
    *error = pose_path + "의 " + reason;
    return std::nullopt;
  }

  std::ifstream config_file(config_path);
  if (!config_file) {
    *error = config_path + "를 열 수 없습니다";
    return std::nullopt;
  }
  const auto config = parseConfig(config_file, &reason);
  if (!config) {
    *error = config_path + "의 " + reason;
    return std::nullopt;
  }

  PrepareSettings settings;
  settings.pose = *pose;
  settings.duration_s = config->prepare_time_s;
  settings.gain_scale = config->gain_scale;
  return settings;
}
