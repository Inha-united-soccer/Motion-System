#pragma once
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <utility>
#include <vector>

#include "common/config.h"
#include "guard/command_watch.h"
#include "guard/guard_logic.h"
#include "guard/runner_process.h"
#include "robot/buttons.h"
#include "robot/joint_io.h"
#include "robot/led.h"
#include "robot/mode.h"

// 감시 프로그램의 본체. F1과 로봇 모드를 맡는다.
// 모션 프로그램이 죽거나 이 프로그램이 끝날 때 로봇이 CUSTOM에 남지 않게 한다.
class Guard {
 public:
  // connectRobot() 뒤에 만든다.
  Guard(const Config& config, RunnerProcess* runner);

  // stop이 true가 되거나 모션 프로그램이 끝날 때까지 돈다. 로봇과 모션 프로그램을 정리한 뒤
  // 종료 코드를 돌려준다. 모션 프로그램이 먼저 끝났으면 1이다.
  int run(const std::atomic<bool>& stop);

 private:
  void onButton(int button, int event);  // 수신 스레드
  void onCommand(bool limp);             // 수신 스레드
  void handleButtons();
  void checkMode();
  void requestMode();
  bool commandsAreSafe();
  void setEntryPolicy(int policy);
  void showState();
  void shutdown();

  RunnerProcess* runner_;
  GuardLogic logic_;
  const char* shown_;  // 마지막으로 출력한 감시 상태
  RobotMode last_mode_ = RobotMode::kUnknown, wanted_ = RobotMode::kUnknown;
  std::optional<RobotMode> shown_mode_;
  CommandWatch::Verdict shown_verdict_ = CommandWatch::Verdict::kSafe;
  double next_request_ = 0;
  int last_answer_ = -1;
  bool policy_changed_ = false;

  std::mutex mutex_;  // events_와 watch_를 지킨다
  std::condition_variable wake_;
  std::vector<std::pair<ButtonEvent, double>> events_;
  CommandWatch watch_;

  // 아래는 만들어지는 순간부터 다른 스레드가 위의 값을 쓰기 시작하므로 마지막에 둔다.
  ModeClient mode_client_;
  Led led_;
  ButtonListener buttons_;
  JointCommandListener commands_;
};
