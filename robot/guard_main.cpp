// 감시 프로그램. F1과 로봇 모드를 맡고, 모션 프로그램을 자식으로 켠다.
// 모션 프로그램이 죽거나 이 프로그램이 끝날 때 로봇이 CUSTOM에 남지 않게 한다.
#include <fcntl.h>
#include <sys/file.h>
#include <sys/prctl.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <booster/robot/device/light/light_control_client.hpp>

#include "core/command_watch.h"
#include "core/guard_logic.h"
#include "robot/common.h"

namespace {

std::atomic<bool> g_stop{false};

const char* stateName(GuardLogic::State state) {
  switch (state) {
    case GuardLogic::State::kEntering: return "CUSTOM으로 바꾸는 중";
    case GuardLogic::State::kRunning: return "동작 중";
    default: return "비상 (F1을 길게 누르면 시작)";
  }
}

class Guard {
 public:
  Guard(const Config& config, pid_t runner)
      : runner_(runner),
        buttons_(config.button_topic, [this](const void* data) { onButton(*static_cast<const ButtonEventMsg*>(data)); }),
        commands_(booster::robot::b1::kTopicJointCtrl,
                  [this](const void* data) { onCommand(*static_cast<const LowCmd*>(data)); }) {
    client_.Init();
    light_.Init();
    buttons_.InitChannel();
    commands_.InitChannel();
  }

  // 끝날 때의 종료 코드를 돌려준다. 모션 프로그램이 먼저 죽으면 1이다.
  int run() {
    logLine("감시 시작: %s", stateName(logic_.state()));
    while (!g_stop) {
      handleButtons();
      requestMode();  // F1을 누르면 모드를 다시 읽기 전에 바로 DAMP를 요청한다
      checkMode();
      if (runnerExited()) {
        logLine("모션 프로그램이 끝났습니다.");
        shutdown();
        return 1;
      }
    }
    logLine("끝내는 중입니다.");
    shutdown();
    return 0;
  }

 private:
  void onButton(const ButtonEventMsg& message) {
    if (message.button() != static_cast<int>(Button::kF1)) return;
    std::lock_guard<std::mutex> lock(mutex_);
    events_.emplace_back(static_cast<ButtonEvent>(message.event()), now());
    wake_.notify_one();
  }

  void onCommand(const LowCmd& message) {
    const auto& motors = message.motor_cmd();
    const bool limp = motors.size() == kJointCount &&
                      std::all_of(motors.begin(), motors.end(), [](const auto& motor) { return motor.kp() == 0.f; });
    std::lock_guard<std::mutex> lock(mutex_);
    watch_.onCommand(limp, now());
  }

  void handleButtons() {
    std::vector<std::pair<ButtonEvent, double>> events;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      wake_.wait_for(lock, std::chrono::milliseconds(50), [this] { return !events_.empty(); });
      events.swap(events_);
    }
    for (const auto& [event, time] : events) logic_.onF1(event, time);
    showState();
  }

  void checkMode() {
    const auto mode = readMode(client_);
    logic_.onMode(mode.value_or(RobotMode::kUnknown), now());
    if (mode) last_mode_ = *mode;
    if (mode != shown_mode_) logLine("로봇 모드: %s", modeName(mode.value_or(RobotMode::kUnknown)));
    shown_mode_ = mode;
    showState();
  }

  void requestMode() {
    const RobotMode wanted = logic_.request();
    if (wanted != wanted_) {
      wanted_ = wanted;
      next_request_ = 0;
      last_answer_ = -1;
      shown_verdict_ = CommandWatch::Verdict::kSafe;
      if (wanted == RobotMode::kCustom) setEntryPolicy(1);
    }
    if (wanted == RobotMode::kUnknown || now() < next_request_) return;

    if (wanted == RobotMode::kCustom && !commandsAreSafe()) return;
    const int answer = client_.ChangeMode(static_cast<booster::robot::RobotMode>(wanted));
    if (answer != last_answer_) logLine("%s 요청: 응답 %d", modeName(wanted), answer);
    last_answer_ = answer;
    next_request_ = now() + (answer == 0 ? 0.5 : 0.05);  // 받아들여졌으면 바뀔 시간을 준다
  }

  // CUSTOM에 들어가는 순간 관절이 움직이지 않을 때만 true.
  bool commandsAreSafe() {
    std::unique_lock<std::mutex> lock(mutex_);
    const auto verdict = watch_.check(now());
    lock.unlock();
    if (verdict != shown_verdict_ && verdict == CommandWatch::Verdict::kStiffCommand) {
      logLine("다른 프로그램이 관절을 움직이는 명령을 보내고 있어 CUSTOM에 들어가지 않습니다. 그 프로그램을 끄세요.");
    } else if (verdict != shown_verdict_ && verdict == CommandWatch::Verdict::kNoLimpCommand) {
      logLine("모션 프로그램이 아직 힘 없는 명령을 보내지 않아 CUSTOM에 들어가지 않습니다.");
    }
    shown_verdict_ = verdict;
    return verdict == CommandWatch::Verdict::kSafe;
  }

  // CUSTOM에 들어갈 때 펌웨어가 할 일. 0: 펌웨어 준비 자세로 이동(기본값), 1: 힘 0.
  // SDK의 SetCustomModeEntryPolicy와 같다. 번호로 부르면 이 함수가 없는 예전 SDK로도 빌드된다.
  void setEntryPolicy(int policy) {
    const auto api = static_cast<booster::robot::b1::LocoApiId>(2056);
    const int answer = client_.SendApiRequest(api, "{\"policy\":" + std::to_string(policy) + "}");
    logLine("CUSTOM 진입 방식 %d 요청: 응답 %d%s", policy, answer, answer == 0 ? "" : " (지원하지 않는 펌웨어일 수 있음)");
    policy_changed_ = answer == 0 && policy != 0;
  }

  void showState() {
    const char* const name = stateName(logic_.state());
    if (std::strcmp(name, shown_) != 0) logLine("감시 상태: %s", name);
    shown_ = name;
  }

  bool runnerExited() {
    if (runner_ > 0 && waitpid(runner_, nullptr, WNOHANG) == runner_) runner_ = -1;
    return runner_ < 0;
  }

  void shutdown() {
    // 우리가 바꾼 것이 아니면 모드를 건드리지 않는다. 걷고 있는 로봇이 쓰러질 수 있다.
    // 지금 모드를 못 읽으면 마지막으로 읽은 모드로 판단한다.
    const bool ours = readMode(client_).value_or(last_mode_) == RobotMode::kCustom ||
                      logic_.state() == GuardLogic::State::kEntering || logic_.request() == RobotMode::kDamping;
    if (ours && changeToDamping(client_)) logLine("DAMP로 바꿨습니다.");

    if (!runnerExited()) kill(runner_, SIGTERM);
    for (const double deadline = now() + 4.0; !runnerExited() && now() < deadline;) usleep(20000);
    if (!runnerExited()) {
      kill(runner_, SIGKILL);
      waitpid(runner_, nullptr, 0);
    }
    light_.StopLEDLightControl();
    if (policy_changed_) setEntryPolicy(0);  // 다른 프로그램에도 적용되는 설정이라 되돌린다
    usleep(200000);                          // LED 요청이 나갈 시간
  }

  pid_t runner_;  // 끝났으면 -1
  GuardLogic logic_;
  const char* shown_ = stateName(GuardLogic::State::kEmergency);
  RobotMode last_mode_ = RobotMode::kUnknown, wanted_ = RobotMode::kUnknown;
  std::optional<RobotMode> shown_mode_;
  CommandWatch::Verdict shown_verdict_ = CommandWatch::Verdict::kSafe;
  double next_request_ = 0;
  int last_answer_ = -1;
  bool policy_changed_ = false;

  std::mutex mutex_;
  std::condition_variable wake_;
  std::vector<std::pair<ButtonEvent, double>> events_;
  CommandWatch watch_;

  B1LocoClient client_;
  booster::robot::light::LightControlClient light_;
  ChannelSubscriber<ButtonEventMsg> buttons_;
  ChannelSubscriber<LowCmd> commands_;
};

// 모션 프로그램을 켠다. start_fd에 한 글자를 쓰면 시작하고, 쓰지 않고 닫으면 그냥 끝난다.
pid_t startRunner(const std::string& path, int* start_fd) {
  int fds[2];
  if (pipe(fds) != 0) return -1;
  fcntl(fds[0], F_SETFD, FD_CLOEXEC);
  fcntl(fds[1], F_SETFD, FD_CLOEXEC);
  const pid_t guard = getpid(), child = fork();
  if (child == 0) {
    prctl(PR_SET_PDEATHSIG, SIGTERM);  // 감시 프로그램이 죽으면 모션 프로그램도 끝낸다
    close(fds[1]);
    char go;
    if (getppid() != guard || read(fds[0], &go, 1) != 1) _exit(1);
    execl(path.c_str(), path.c_str(), static_cast<char*>(nullptr));
    _exit(127);
  }
  close(fds[0]);
  *start_fd = fds[1];
  return child;
}

}  // namespace

int main(int, char** argv) {
  const int lock = open("/tmp/motion_system.lock", O_CREAT | O_RDWR | O_CLOEXEC, 0666);
  if (lock < 0 || flock(lock, LOCK_EX | LOCK_NB) != 0) {
    logLine("이미 실행 중입니다. (%s)", std::strerror(errno));
    return 1;
  }
  const Config config = loadConfig();
  std::signal(SIGPIPE, SIG_IGN);  // ssh가 끊겨 출력이 실패해도 DAMP로 바꾸기 전에 죽지 않는다
  // Ctrl+Z로 멈춰 있으면 F1도 듣지 못한다. 자식도 이 설정을 물려받는다.
  for (int signal : {SIGTSTP, SIGTTIN, SIGTTOU}) std::signal(signal, SIG_IGN);

  // SDK가 스레드를 만들기 전에 fork한다.
  const std::string self = argv[0];
  int start_fd = -1;
  const pid_t runner = startRunner(self.substr(0, self.rfind('/') + 1) + "motion_runner", &start_fd);
  if (runner < 0) {
    logLine("모션 프로그램을 켤 수 없습니다. (%s)", std::strerror(errno));
    return 1;
  }
  for (int signal : {SIGINT, SIGTERM, SIGHUP}) std::signal(signal, [](int) { g_stop = true; });

  useCores(kOtherCores);
  ChannelFactory::Instance()->Init(0, config.network);
  Guard guard(config, runner);
  if (write(start_fd, "1", 1) != 1) logLine("모션 프로그램에 시작 신호를 보내지 못했습니다.");
  close(start_fd);
  _exit(guard.run());  // SDK 정리 과정에서 멈추지 않도록 바로 끝낸다
}
