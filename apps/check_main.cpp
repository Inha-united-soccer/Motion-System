// motion_check: 로봇의 버튼, 관절, LED, 조이스틱, 토픽, 정책 파일을 하나씩 확인한다. 관절 명령과 모드 변경은 보내지 않는다.
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <string>
#include <vector>

#include "common/config.h"
#include "common/cpu.h"
#include "common/log.h"
#include "robot/buttons.h"
#include "robot/connect.h"
#include "robot/joint_io.h"
#include "robot/joints.h"
#include "robot/joystick.h"
#include "robot/led.h"
#include "motion/getup.h"
#include "motion/policy.h"
#include "robot/mode.h"
#include "robot/onnx_model.h"
#include "robot/topics.h"

namespace {

constexpr float kToDeg = 180.f / static_cast<float>(M_PI);

int checkButtons(const std::string& topic) {
  static const char* const kButtons[] = {"F1", "STAND", "WALK"};
  static const char* const kEvents[] = {"PRESS_DOWN",   "PRESS_UP",         "SINGLE_CLICK",    "DOUBLE_CLICK",
                                        "TRIPLE_CLICK", "LONG_PRESS_START", "LONG_PRESS_HOLD", "LONG_PRESS_END"};
  double last = now();
  ButtonListener listener(topic, [&last](int button, int event) {
    const double t = now();
    logLine("버튼 %d(%s)  이벤트 %d(%s)  앞 이벤트에서 %.2f초", button, button >= 0 && button < 3 ? kButtons[button] : "?",
            event, event >= 0 && event < 8 ? kEvents[event] : "?", t - last);
    last = t;
  });
  logLine("%s 신호를 기다립니다. 버튼을 눌러 보세요. 끝내기: Ctrl+C", topic.c_str());
  for (;;) pause();
}

int checkJoints() {
  std::mutex mutex;
  JointState latest;
  int count = 0, bad = 0;
  double last = 0, longest = 0;
  JointStateListener listener([&](const JointState* state) {
    std::lock_guard<std::mutex> lock(mutex);
    if (!state) {
      ++bad;
      return;
    }
    latest = *state;
    const double t = now();
    if (last > 0) longest = std::max(longest, t - last);
    last = t;
    ++count;
  });
  ModeClient mode_client;

  double start = now();
  for (;;) {
    usleep(500000);
    const auto mode = mode_client.read();
    std::unique_lock<std::mutex> lock(mutex);
    const JointState state = latest;
    const double hz = count / (now() - start), gap = longest;
    const int received = count, rejected = bad;
    count = bad = 0;
    longest = 0;
    start = now();
    lock.unlock();

    std::printf("\n모드 %s", modeName(mode.value_or(RobotMode::kUnknown)));
    if (rejected > 0) std::printf("  주의: 잘못된 관절 상태 %d개 (관절이 22개가 아니거나 숫자가 아닌 값)", rejected);
    if (received == 0) {
      std::printf("  관절 상태가 들어오지 않습니다.\n");
      std::fflush(stdout);
      continue;
    }
    std::printf("  수신 %.0f Hz, 가장 긴 간격 %.1f ms\n기울기 좌우 %.1f° 앞뒤 %.1f°  각속도 %.1f %.1f %.1f °/s\n", hz,
                gap * 1000, state.roll * kToDeg, state.pitch * kToDeg, state.gyro[0] * kToDeg, state.gyro[1] * kToDeg,
                state.gyro[2] * kToDeg);
    // 정책에 넣는 중력 방향(몸에서 본 아래쪽). 식은 motion/policy.cpp, motion/getup.cpp와 같다.
    // 일어나기 정책은 이 값으로 누운 방향을 안다. 로봇을 눕혀 보고 값이 맞는지, ±90° 근처에서 튀지 않는지 본다.
    std::printf("중력 방향 x %.2f y %.2f z %.2f  (서 있으면 z가 -1, 엎드리면 x가 +1, 뒤로 누우면 x가 -1)\n", std::sin(state.pitch),
                -std::cos(state.pitch) * std::sin(state.roll), -std::cos(state.pitch) * std::cos(state.roll));
    for (std::size_t i = 0; i < kJointCount; ++i) {
      const auto& joint = kJoints[i];
      std::printf("  %2zu %-21s %7.1f°   (범위 %.0f ~ %.0f°)\n", i, joint.name, state.q[i] * kToDeg, joint.min * kToDeg,
                  joint.max * kToDeg);
    }
    std::fflush(stdout);
  }
}

int checkLed(int r, int g, int b) {
  Led led;
  sleep(1);  // 통신이 연결될 시간
  const Rgb color{static_cast<uint8_t>(r), static_cast<uint8_t>(g), static_cast<uint8_t>(b)};
  logLine("LED %d %d %d를 3초 켭니다. 응답 %d", r, g, b, led.setColor(color));
  sleep(3);
  logLine("펌웨어 색으로 돌려줍니다. 응답 %d", led.release());
  sleep(1);
  return 0;
}

// 조이스틱 신호가 올 때마다 한 줄씩 보여 준다. 스틱을 움직이면 신호가 아주 자주 오므로, 값만 바뀐 것은 0.05초에 한 줄만 보여 준다.
int checkJoystick(const std::string& topic) {
  std::mutex mutex;
  int count = 0;
  double last = 0, printed = 0;
  Joystick shown;
  bool first = true;
  JoystickListener listener(topic, [&](const Joystick& j) {
    std::lock_guard<std::mutex> lock(mutex);
    const double t = now();
    ++count;
    const bool changed = first || j.connected != shown.connected || j.lb != shown.lb || j.rb != shown.rb ||
                         j.lt != shown.lt || j.rt != shown.rt;
    if (changed || t - printed >= 0.05) {
      if (j.connected) {
        logLine("연결 1  왼쪽 스틱 앞 %+.2f 왼 %+.2f  오른쪽 스틱 앞 %+.2f 왼 %+.2f  LB %d RB %d LT %d RT %d  앞 신호에서 %.2f초",
                j.move_forward, j.move_left, j.aim_forward, j.aim_left, j.lb, j.rb, j.lt, j.rt, first ? 0.0 : t - last);
      } else {
        logLine("조이스틱이 빠졌습니다");
      }
      printed = t;
      shown = j;
      first = false;
    }
    last = t;
  });
  logLine("%s 신호를 기다립니다. 조이스틱을 켜고 스틱과 버튼을 움직여 보세요. 끝내기: Ctrl+C", topic.c_str());
  for (;;) {
    sleep(1);
    std::lock_guard<std::mutex> lock(mutex);
    if (count > 0) logLine("(지난 1초 동안 신호 %d개)", count);
    count = 0;
  }
}

// 토픽 네 개가 들어오는지 1초마다 보여 준다.
int checkTopics(const TopicNames& names) {
  struct Seen {
    int count = 0;
    float a = 0, b = 0, c = 0;
    bool kick = false, getup = false;
  };
  std::mutex mutex;
  Seen ball, goal, head;
  const auto store = [&mutex](Seen* seen) {
    return [&mutex, seen](float a, float b, float c) {
      std::lock_guard<std::mutex> lock(mutex);
      ++seen->count;
      seen->a = a;
      seen->b = b;
      seen->c = c;
    };
  };
  TopicListener::Handlers handlers;
  handlers.ball = store(&ball);
  handlers.goal = [&mutex, &goal](float x, float y, float theta, bool kick, bool getup) {
    std::lock_guard<std::mutex> lock(mutex);
    ++goal.count;
    goal.a = x;
    goal.b = y;
    goal.c = theta;
    goal.kick = kick;
    goal.getup = getup;
  };
  handlers.head = store(&head);
  TopicListener listener(names, handlers);
  logLine("토픽을 기다립니다. 끝내기: Ctrl+C");

  const auto show = [](const char* label, const std::string& topic, const Seen& seen, const char* format) {
    std::printf("%s %-24s ", label, topic.c_str());
    if (seen.count == 0) {
      std::printf("(안 옴)\n");
    } else {
      std::printf("%3d Hz  ", seen.count);
      std::printf(format, seen.a, seen.b, seen.c);
      std::printf("\n");
    }
  };
  for (;;) {
    sleep(1);
    std::lock_guard<std::mutex> lock(mutex);
    std::printf("\n");
    show("공  ", names.ball, ball, "x %.2f y %.2f conf %.2f");
    // 걷기와 킥은 한 토픽이다. 킥이면 theta가 찰 방향이고 x, y는 쓰지 않는다.
    // 줄 끝의 "허락"은 일어나기 허락(angular.x)이다. 켬이면 넘어졌을 때 스스로 일어난다.
    show("명령", names.goal, goal,
         goal.kick ? (goal.getup ? "킥  (x %.2f y %.2f) 찰 방향 %.2f  허락 켬" : "킥  (x %.2f y %.2f) 찰 방향 %.2f  허락 끔")
                   : (goal.getup ? "걷기 x %.2f y %.2f theta %.2f  허락 켬" : "걷기 x %.2f y %.2f theta %.2f  허락 끔"));
    show("머리", names.head, head, "(x %.0f) pitch %.2f yaw %.2f");
    std::fflush(stdout);
    ball.count = goal.count = head.count = 0;
  }
}

// 정책 파일을 읽어, 정해진 입력을 넣었을 때의 출력과 계산 시간을 보여 준다. 로봇과 통신하지 않는다.
// fill(i)가 입력의 i번째 값이다. 같은 입력을 기준 스크립트에 넣은 출력과 비교해 파일이 맞는지 본다.
template <typename Fill>
int checkModel(const std::string& path, int inputs, int outputs, Fill fill) {
  std::string error;
  const auto model = OnnxModel::load(path, inputs, outputs, &error);
  if (!model) {
    logLine("%s", error.c_str());
    return 1;
  }
  std::vector<float> input(inputs), output(outputs, 0.f);
  for (int i = 0; i < inputs; ++i) input[i] = fill(i);
  if (!model->run(input.data(), output.data())) {
    logLine("계산에 실패했습니다.");
    return 1;
  }
  std::printf("출력 %d개:", outputs);
  for (float value : output) std::printf(" %.6f", value);
  std::printf("\n");

  // 제어 스레드와 같은 코어에서 잰다.
  useCores({kControlCore});
  constexpr int kRuns = 1000;
  double total = 0, longest = 0;
  for (int i = 0; i < kRuns; ++i) {
    const double start = now();
    model->run(input.data(), output.data());
    const double took = now() - start;
    total += took;
    longest = std::max(longest, took);
  }
  std::printf("계산 평균 %.3f ms, 최대 %.3f ms (%d번, %d번 코어)\n", total / kRuns * 1000, longest * 1000, kRuns, kControlCore);
  return 0;
}

// 걷기 정책. 비교할 기준: scripts/policy_reference.py
int checkPolicy(const std::string& path) {
  return checkModel(path, kPolicyInputs, kPolicyOutputs, [](int i) { return static_cast<float>(std::sin(0.37 * i)); });
}

// 일어나기 정책. 비교할 기준: scripts/getup_reference.py가 화면에 내는 22개 (docs/check-stage-getup.md에도 적혀 있다)
int checkGetUp(const std::string& path) {
  return checkModel(path, kGetUpInputs, kGetUpOutputs, [](int i) { return 0.01f * static_cast<float>(i % 7 - 3); });
}

int usage() {
  std::puts("사용법 (motion_system 폴더에서):\n"
            "  ./build/motion_check buttons [--topic 신호이름]\n"
            "  ./build/motion_check joints\n"
            "  ./build/motion_check led 빨강 초록 파랑   (0~255)\n"
            "  ./build/motion_check joystick             조이스틱 신호 (이름은 config/topics.cfg)\n"
            "  ./build/motion_check topics               공, 목표, 킥, 머리 토픽이 들어오는지\n"
            "  ./build/motion_check policy [파일]        정책 파일의 출력과 계산 시간 (기본: motion.cfg의 policy_file)\n"
            "  ./build/motion_check getup [파일]         일어나기 정책 파일의 출력과 계산 시간 (기본: motion.cfg의 getup_file)");
  return 1;
}

}  // namespace

int main(int argc, char** argv) {
  const std::string command = argc > 1 ? argv[1] : "";
  const bool buttons = command == "buttons" && (argc == 2 || (argc == 4 && std::string(argv[2]) == "--topic"));
  const bool led = command == "led" && argc == 5;
  const bool joystick = command == "joystick" && argc == 2, topics = command == "topics" && argc == 2;
  const bool policy = command == "policy" && (argc == 2 || argc == 3), getup = command == "getup" && (argc == 2 || argc == 3);
  if (!buttons && !led && !joystick && !topics && !policy && !getup && !(command == "joints" && argc == 2)) return usage();

  int color[3] = {0, 0, 0};
  for (int i = 0; led && i < 3; ++i) {
    char* end;
    const long value = std::strtol(argv[i + 2], &end, 10);
    if (end == argv[i + 2] || *end || value < 0 || value > 255) return usage();
    color[i] = static_cast<int>(value);
  }

  const Config config = loadConfig();
  if (policy) return checkPolicy(argc == 3 ? argv[2] : config.policy_file);
  if (getup) return checkGetUp(argc == 3 ? argv[2] : config.getup_file);
  useCores(kOtherCores);
  connectRobot(config.network);
  if (buttons) return checkButtons(argc == 4 ? argv[3] : config.button_topic);
  if (led) return checkLed(color[0], color[1], color[2]);
  if (joystick) return checkJoystick(loadTopicNames().joystick);
  if (topics) return checkTopics(loadTopicNames());
  return checkJoints();
}
