#include "motion/runner.h"

#include <unistd.h>

#include <chrono>
#include <cmath>

#include "common/cpu.h"
#include "common/log.h"
#include "motion/limp.h"

namespace {

constexpr float kToRad = static_cast<float>(M_PI) / 180.f;
constexpr auto kJointStateTimeout = std::chrono::milliseconds(20);  // 관절 상태가 이만큼 안 오면 힘을 뺀다
constexpr double kModeTimeout = 2.0;                                // 모드를 이만큼 못 읽으면 모르는 것으로 본다
constexpr int kRealtimePriority = 20;

}  // namespace

Runner::Runner(const Config& config)
    : machine_(config.hold_s, config.upright_deg * kToRad, config.upright_gyro_dps * kToRad),
      joint_states_([this](const JointState* state) { onJointState(state); }),
      buttons_(config.button_topic, [this](int button, int event) { onButton(button, event); }) {
  // 여기까지 만들어진 수신 스레드는 5번 코어를 쓴다. 이제부터 만드는 스레드는 0~3번을 쓴다.
  useCores(kOtherCores);
  indicator_ = std::make_unique<StateIndicator>(config);
  indicator_->show(MotionState::kEmergency);
  control_ = std::thread([this] { controlLoop(); });
}

void Runner::run(const std::atomic<bool>& stop) {
  logLine("모션 프로그램 시작");
  double next_report = now() + 5.0;
  while (!stop) {
    updateMode();
    if (now() >= next_report) {
      report(5.0);
      next_report += 5.0;
    }
    usleep(50000);
  }

  // 힘 없는 명령을 계속 보내면서 DAMP로 바꾼 뒤 끝낸다.
  stopping_ = true;
  usleep(100000);
  if (mode_client_.read().value_or(mode_) == RobotMode::kCustom) mode_client_.changeToDamping();
  finished_ = true;
  control_.join();
  indicator_.reset();
  logLine("모션 프로그램 끝");
  usleep(200000);  // LED 요청이 나갈 시간
}

void Runner::onJointState(const JointState* state) {
  if (!state) {
    ++bad_states_;
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  measured_.joints = *state;
  ++measured_.count;
  wake_.notify_one();
}

void Runner::onButton(int button, int event) {
  if (button < 0 || button > 2) return;
  std::lock_guard<std::mutex> lock(mutex_);
  inputs_.push_back({static_cast<Button>(button), static_cast<ButtonEvent>(event), now()});
}

void Runner::updateMode() {
  if (const auto mode = mode_client_.read()) {
    mode_ = *mode;
    mode_time_ = now();
  }
}

void Runner::controlLoop() {
  useCores({kControlCore});
  useRealtimePriority(kRealtimePriority);

  MotionState shown = MotionState::kEmergency;
  unsigned long seen = 0;
  double last_send = 0;

  while (!finished_) {
    Measured m;
    std::vector<ButtonInput> inputs;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      wake_.wait_for(lock, kJointStateTimeout, [&] { return measured_.count != seen; });
      m = measured_;
      inputs.swap(inputs_);
    }
    Sensors sensors;
    sensors.low_state_ok = m.count != seen;
    sensors.mode = now() - mode_time_ < kModeTimeout ? mode_.load() : RobotMode::kUnknown;
    sensors.roll = m.joints.roll;
    sensors.pitch = m.joints.pitch;
    sensors.gyro = m.joints.gyro;
    seen = m.count;

    for (const auto& input : inputs) machine_.onButton(input.button, input.event, input.time);
    const MotionState state = stopping_ ? MotionState::kEmergency : machine_.update(sensors, now());
    if (state != shown) {
      indicator_->show(state);
      shown = state;
    }
    if (m.count == 0) continue;  // 관절 각도를 모르는 동안에는 명령을 보내지 않는다

    commands_.send(limpCommand(m.joints.q));  // 1단계: 어떤 상태에서도 힘을 주지 않는다
    const double t = now();
    if (last_send > 0 && t - last_send > longest_gap_) longest_gap_ = t - last_send;
    last_send = t;
    ++writes_;
  }
}

void Runner::report(double seconds) {
  const int writes = writes_.exchange(0), bad = bad_states_.exchange(0);
  logLine("관절 명령 %.0f Hz, 가장 긴 간격 %.1f ms", writes / seconds, longest_gap_.exchange(0.0) * 1000);
  if (writes == 0) logLine("주의: 관절 상태(rt/low_state)가 들어오지 않습니다.");
  if (bad > 0) logLine("주의: 잘못된 관절 상태 %d개를 버렸습니다.", bad);
}
