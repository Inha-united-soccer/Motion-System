#include <sstream>
#include "common/config.h"
#include "check.h"
static std::optional<Config> parse(const char* text, std::string* e) { std::istringstream s(text); return parseConfig(s, e); }
int main() {
  std::string e;
  CHECK(parse("", &e)->hold_s == 2.0);                                              // 안 적으면 기본값
  CHECK(parse("", &e)->gain_scale == 0.3f);                                         // 힘은 안 적으면 약하게
  auto c = parse("button_topic rt/button_even2  # 설명\nled_limp 1 2 3\n", &e);
  CHECK(c && c->button_topic == "rt/button_even2" && c->led_limp.g == 2);
  CHECK(!parse("hold 2\n", &e) && e.find("hold") != std::string::npos);             // 모르는 이름
  CHECK(!parse("gain_scale 1.5\n", &e));                                            // 0~1만
  CHECK(!parse("hold_s 0\n", &e) && !parse("prepare_time_s 0.2\n", &e));            // 0.5초 이상만
  CHECK(!parse("led_limp 1 2\n", &e) && !parse("led_limp 1 2 300\n", &e));
}
