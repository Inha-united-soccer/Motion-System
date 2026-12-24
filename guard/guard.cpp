#include "guard/guard.h"

#include <unistd.h>

#include <chrono>
#include <cstring>

#include "common/log.h"

namespace {

const char* stateName(GuardLogic::State state) {
  switch (state) {
    case GuardLogic::State::kEntering: return "CUSTOM으로 바꾸는 중";
    case GuardLogic::State::kRunning: return "동작 중";
    default: return "비상 (F1을 길게 누르면 시작)";
  }
}

}  // namespace

Guard::Guard(const Config& config, RunnerProcess* runner)
    : runner_(runner),
      shown_(stateName(GuardLogic::State::kEmergency)),
      buttons_(config.button_topic, [this](int button, int event) { onButton(button, event); }),
      commands_([this](bool limp) { onCommand(limp); }) {}

int Guard::run(const std::atomic<bool>& stop) {
  logLine("감시 시작: %s", stateName(logic_.state()));
  while (!stop) {
    handleButtons();
    requestMode();  // F1을 누르면 모드를 다시 읽기 전에 바로 DAMP를 요청한다
    checkMode();
    if (runner_->exited()) {
      logLine("모션 프로그램이 끝났습니다.");
      shutdown();
      return 1;
    }
  }
  logLine("끝내는 중입니다.");
  shutdown();
  return 0;
}

void Guard::onButton(int button, int event) {
  if (button != static_cast<int>(Button::kF1)) return;
  std::lock_guard<std::mutex> lock(mutex_);
  events_.emplace_back(static_cast<ButtonEvent>(event), now());
  wake_.notify_one();
}

void Guard::onCommand(bool limp) {
  std::lock_guard<std::mutex> lock(mutex_);
  watch_.onCommand(limp, now());
}

// F1 신호를 최대 50 ms 기다렸다가 규칙에 넘긴다.
void Guard::handleButtons() {
  std::vector<std::pair<ButtonEvent, double>> events;
  {
    std::unique_lock<std::mutex> lock(mutex_);
    wake_.wait_for(lock, std::chrono::milliseconds(50), [this] { return !events_.empty(); });
    events.swap(events_);
  }
  for (const auto& [event, time] : events) logic_.onF1(event, time);
  showState();
}

void Guard::checkMode() {
  const auto mode = mode_client_.read();
  logic_.onMode(mode.value_or(RobotMode::kUnknown), now());
  if (mode) last_mode_ = *mode;
  if (mode != shown_mode_) logLine("로봇 모드: %s", modeName(mode.value_or(RobotMode::kUnknown)));
  shown_mode_ = mode;
  showState();
}

// 규칙이 원하는 모드가 있으면 로봇에 요청한다. 될 때까지 되풀이한다.
void Guard::requestMode() {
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
  const int answer = mode_client_.change(wanted);
  if (answer != last_answer_) logLine("%s 요청: 응답 %d", modeName(wanted), answer);
  last_answer_ = answer;
  next_request_ = now() + (answer == 0 ? 0.5 : 0.05);  // 받아들여졌으면 바뀔 시간을 준다
}

// CUSTOM에 들어가는 순간 관절이 움직이지 않을 때만 true.
bool Guard::commandsAreSafe() {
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

// CUSTOM에 들어갈 때 펌웨어가 할 일을 정한다. 0: 펌웨어 준비 자세로 이동(기본값), 1: 힘 0.
void Guard::setEntryPolicy(int policy) {
  const int answer = mode_client_.setCustomEntryPolicy(policy);
  logLine("CUSTOM 진입 방식 %d 요청: 응답 %d%s", policy, answer, answer == 0 ? "" : " (지원하지 않는 펌웨어일 수 있음)");
  policy_changed_ = answer == 0 && policy != 0;
}

void Guard::showState() {
  const char* const name = stateName(logic_.state());
  if (std::strcmp(name, shown_) != 0) logLine("감시 상태: %s", name);
  shown_ = name;
}

void Guard::shutdown() {
  // 우리가 바꾼 것이 아니면 모드를 건드리지 않는다. 걷고 있는 로봇이 쓰러질 수 있다.
  // 지금 모드를 못 읽으면 마지막으로 읽은 모드로 판단한다.
  const bool ours = mode_client_.read().value_or(last_mode_) == RobotMode::kCustom ||
                    logic_.state() == GuardLogic::State::kEntering || logic_.request() == RobotMode::kDamping;
  if (ours && mode_client_.changeToDamping()) logLine("DAMP로 바꿨습니다.");

  runner_->stop();
  led_.release();
  if (policy_changed_) setEntryPolicy(0);  // 다른 프로그램에도 적용되는 설정이라 되돌린다
  usleep(200000);                          // LED 요청이 나갈 시간
}
