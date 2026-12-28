#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include "motion/pose_file.h"
#include "robot/joints.h"
#include "check.h"
static std::string file(const std::string& knee) {
  std::string t = "# 관절 각도 kp kd\n";
  for (auto& j : kJoints) t += j.name + (std::string(j.name) == "Left_Knee_Pitch" ? knee : " 0 80 4") + "\n";
  return t;
}
static std::optional<JointCommand> parse(const std::string& t, std::string* e) { std::istringstream s(t); return parsePreparePose(s, e); }
static void write(const std::filesystem::path& path, const std::string& text) { std::ofstream(path) << text; }
int main() {
  std::string e;
  auto p = parse(file(" 90 70 3  # 설명"), &e);
  CHECK(p && std::fabs(p->q[13] - 1.5708f) < 1e-4f && p->kp[13] == 70 && p->kd[13] == 3);
  CHECK(!parse(file(" -1 80 4"), &e) && e.find("Left_Knee_Pitch") != std::string::npos);  // 무릎은 0° 아래로 못 간다
  CHECK(!parse(file(" 0 800 4"), &e) && !parse(file(" 0 80 40"), &e));                    // kp 0~400, kd 0~10
  CHECK(!parse(file(" 0 -1 4"), &e) && !parse(file(" 0 80 -1"), &e));
  CHECK(!parse(file(" 0 80"), &e) && !parse(file(" nan 80 4"), &e) && !parse(file(" 0 80 4 9"), &e));
  CHECK(!parse(file(" 0 80 4\nLeft_Knee_Pitch 0 80 4"), &e));                             // 두 번 나온 관절
  CHECK(!parse("Head_Yaw 0 10 1\n", &e) && !parse("Left_Knee 0 80 4\n", &e));             // 빠진 관절, 모르는 이름

  // 저장소에 들어 있는 자세 파일과 설정 파일은 읽을 수 있어야 한다.
  auto shipped = loadPrepareSettings("config", &e);
  if (!shipped) std::printf("%s\n", e.c_str());
  CHECK(shipped);

  const auto dir = std::filesystem::temp_directory_path() / "motion_system_test_pose_file";
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  CHECK(!loadPrepareSettings(dir.string(), &e) && e.find("prepare_pose.txt") != std::string::npos);  // 파일이 없음
  write(dir / "prepare_pose.txt", file(" 30 80 4"));
  CHECK(!loadPrepareSettings(dir.string(), &e) && e.find("motion.cfg") != std::string::npos);
  write(dir / "motion.cfg", "gain_scale 0.3\nprepare_time_s 3\n");
  auto s = loadPrepareSettings(dir.string(), &e);
  CHECK(s && s->gain_scale == 0.3f && s->duration_s == 3.0 && std::fabs(s->pose.q[13] - 0.5236f) < 1e-4f);
  write(dir / "motion.cfg", "gain_scale 3\n");  // 설정이 잘못됨
  CHECK(!loadPrepareSettings(dir.string(), &e) && e.find("motion.cfg") != std::string::npos);
  write(dir / "motion.cfg", "");
  s = loadPrepareSettings(dir.string(), &e);
  CHECK(s && s->gain_scale == 0.3f);  // 설정에 힘을 안 적었으면 약한 힘으로
  write(dir / "prepare_pose.txt", file(" 300 80 4"));  // 자세가 잘못됨
  CHECK(!loadPrepareSettings(dir.string(), &e) && e.find("prepare_pose.txt") != std::string::npos);
  std::filesystem::remove_all(dir);
}
