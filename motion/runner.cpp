#include "motion/runner.h"

#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>

#include "common/cpu.h"
#include "common/log.h"

namespace {

constexpr float kToRad = static_cast<float>(M_PI) / 180.f;
constexpr auto kTick = std::chrono::milliseconds(20);  // 관절 상태가 안 와도 이 간격으로는 명령을 보낸다
constexpr double kJointStateLost = 0.1;                // 관절 상태가 이만큼(초) 안 오면 끊긴 것으로 보고 힘을 뺀다
constexpr double kModeTimeout = 2.0;                   // 모드를 이만큼(초) 못 읽으면 모르는 것으로 본다
constexpr int kRealtimePriority = 20;

// 설정 파일의 값을 상태 규칙이 쓰는 단위(rad, 초)로 옮긴다.
StateSettings stateSettings(const Config& config) {
  StateSettings s;
  s.hold_s = config.hold_s;
  s.upright_rad = config.upright_deg * kToRad;
  s.upright_gyro = config.upright_gyro_dps * kToRad;
  s.fall_angle_rad = config.fall_angle_deg * kToRad;
  s.fall_confirm_s = config.fall_confirm_s;
  s.fall_hold_s = config.fall_hold_s;
  return s;
}

}  // namespace

Runner::Runner(const Config& config)
    : machine_(stateSettings(config)),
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
  double last_state = 0, last_send = 0;

  while (!finished_) {
    Measured m;
    std::vector<ButtonInput> inputs;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      wake_.wait_for(lock, kTick, [&] { return measured_.count != seen; });
      m = measured_;
      inputs.swap(inputs_);
    }
    const double t = now();
    const bool fresh = m.count != seen;  // 이번에 새 관절 상태를 받았다
    if (fresh) last_state = t;
    seen = m.count;

    Sensors sensors;
    sensors.low_state_ok = m.count != 0 && t - last_state < kJointStateLost;
    sensors.mode = t - mode_time_ < kModeTimeout ? mode_.load() : RobotMode::kUnknown;
    // 준비 자세는 방금 받은 각도에서 출발해야 튀지 않는다. 그래서 새 상태를 받은 때에만 STAND를 받아 준다.
    sensors.prepare_ready = fresh && commander_.prepareReady();
    sensors.roll = m.joints.roll;
    sensors.pitch = m.joints.pitch;
    sensors.gyro = m.joints.gyro;

    for (const auto& input : inputs) machine_.onButton(input.button, input.event, input.time);
    const MotionState state = stopping_ ? MotionState::kEmergency : machine_.update(sensors, t);
    if (state != shown) {
      if (state == MotionState::kLimp) loadPrepare();
      commander_.enter(state, m.joints.q, t);
      indicator_->show(state);
      shown = state;
    }
    if (m.count == 0) continue;  // 관절 각도를 모르는 동안에는 명령을 보내지 않는다

    // 앞뒤와 좌우 가운데 더 많이 기울어진 쪽을 본다.
    const float tilt = std::max(std::fabs(m.joints.roll), std::fabs(m.joints.pitch));
    commands_.send(commander_.command(m.joints.q, tilt, t));
    if (last_send > 0 && t - last_send > longest_gap_) longest_gap_ = t - last_send;
    last_send = t;
    ++writes_;
  }
}

// 준비 자세 값을 파일에서 다시 읽는다. 힘 없음에 들어올 때마다 부르므로, 값을 고친 뒤 프로그램을 다시 켜지 않아도 된다.
// 이때는 관절에 힘이 없어서 파일을 읽느라 명령이 잠깐 늦어도 괜찮다.
void Runner::loadPrepare() {
  std::string error;
  const auto settings = loadPrepareSettings("config", &error);
  if (settings) {
    logLine("준비 자세를 읽었습니다 (이동 %.1f초).", settings->duration_s);
  } else {
    logLine("주의: 준비 자세를 읽지 못해 STAND가 동작하지 않습니다. %s", error.c_str());
  }
  commander_.setPrepare(settings);
}

void Runner::report(double seconds) {
  const int writes = writes_.exchange(0), bad = bad_states_.exchange(0);
  logLine("관절 명령 %.0f Hz, 가장 긴 간격 %.1f ms", writes / seconds, longest_gap_.exchange(0.0) * 1000);
  if (writes == 0) logLine("주의: 관절 상태(rt/low_state)가 들어오지 않습니다.");
  if (bad > 0) logLine("주의: 잘못된 관절 상태 %d개를 버렸습니다.", bad);
}
