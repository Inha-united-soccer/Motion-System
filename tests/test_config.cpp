#include <fstream>
#include <sstream>
#include "common/config.h"
#include "check.h"
static std::optional<Config> parse(const char* text, std::string* e) { std::istringstream s(text); return parseConfig(s, e); }
int main() {
  std::string e;
  CHECK(parse("", &e)->hold_s == 2.0);                                              // 안 적으면 기본값
  auto c = parse("button_topic rt/button_even2  # 설명\nled_limp 1 2 3\n", &e);
  CHECK(c && c->button_topic == "rt/button_even2" && c->led_limp.g == 2);
  CHECK(!parse("hold 2\n", &e) && e.find("hold") != std::string::npos);             // 모르는 이름
  CHECK(!parse("gain_scale 0.3\n", &e));                                            // 힘 조절 설정은 없앴다
  CHECK(!parse("hold_s 0\n", &e) && !parse("prepare_time_s 0.2\n", &e));            // 0.5초 이상만
  CHECK(!parse("led_limp 1 2\n", &e) && !parse("led_limp 1 2 300\n", &e));

  // 3단계: 정책, 조이스틱, 넘어짐 설정
  CHECK(parse("", &e)->policy_file == "models/walk_kick.onnx" && !parse("led_fall 9 8 7\n", &e));  // 넘어짐의 색은 따로 없다
  CHECK(parse("joy_kick_button lt\n", &e)->joy_kick_button == "lt" && !parse("joy_kick_button a\n", &e));
  // rb는 일어나기 신호라 킥 버튼으로 쓸 수 없다
  CHECK(!parse("joy_kick_button rb\n", &e) && e.find("rb") != std::string::npos);
  CHECK(parse("joy_kick_button rt\n", &e)->joy_kick_button == "rt");
  CHECK(!parse("fall_angle_deg 10\n", &e) && !parse("joy_deadzone 1\n", &e) && !parse("command_timeout_s 0\n", &e));
  { auto k = parse("joy_max_x 0.5\nfall_hold_s 3\npolicy_blend_s 2\nhead_timeout_s 1\n", &e);
    CHECK(k && k->joy_max_x == 0.5f && k->fall_hold_s == 3.0 && k->policy_blend_s == 2.0 && k->head_timeout_s == 1.0); }
  { std::ifstream f("config/motion.cfg"); CHECK(f && parseConfig(f, &e)); }                         // 저장소의 파일이 읽힌다

  // 토픽 이름
  auto topics = [](const char* text, std::string* error) { std::istringstream s(text); return parseTopicNames(s, error); };
  CHECK(topics("", &e)->ball == "/booster_vision/ball" && topics("", &e)->joystick == "rt/remote_controller_state");
  { auto t = topics("ball_topic /a/ball  # 설명\ngoal_topic /g\n", &e);
    CHECK(t && t->ball == "/a/ball" && t->goal == "/g" && t->head == "/motion_system/head"); }
  CHECK(!topics("kick_topic /motion_system/kick\n", &e) && e.find("kick_topic") != std::string::npos);  // 킥 토픽은 없어졌다. 킥은 goal_topic으로 온다
  CHECK(!topics("ball_topik /a\n", &e) && e.find("ball_topik") != std::string::npos);              // 모르는 이름
  CHECK(!topics("ball_topic ball\n", &e) && !topics("ball_topic /a /b\n", &e));                   // "/"나 "rt/"로 시작하는 이름 하나
  CHECK(!topics("ball_topic /\n", &e) && !topics("joystick_topic rt/\n", &e));
  CHECK(ddsTopicName("/booster_vision/ball") == "rt/booster_vision/ball" && ddsTopicName("rt/x") == "rt/x");
  { std::ifstream f("config/topics.cfg"); auto t = f ? parseTopicNames(f, &e) : std::nullopt;
    CHECK(t && t->ball == "/booster_vision/ball"); }                                                // 저장소의 파일이 읽힌다
}
