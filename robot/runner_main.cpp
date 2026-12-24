// 모션 프로그램. 관절 명령, LED, 음성을 맡는다. motion_guard가 켠다.
#include <pthread.h>
#include <sched.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstring>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "core/motion_state.h"
#include "core/prepare.h"
#include "robot/common.h"
#include "robot/outputs.h"

namespace {

constexpr float kToRad = static_cast<float>(M_PI) / 180.f;
constexpr auto kLowStateTimeout = std::chrono::milliseconds(20);  // 관절 상태가 이만큼 안 오면 힘을 뺀다
constexpr double kModeTimeout = 2.0;                              // 모드를 이만큼 못 읽으면 모르는 것으로 본다
constexpr int kRealtimePriority = 20;

std::atomic<bool> g_stop{false};

struct Measured {
  unsigned long count = 0;  // 지금까지 받은 개수. 0이면 아직 못 받음
  JointArray q{};
  float roll = 0, pitch = 0;
  std::array<float, 3> gyro{};
};

struct ButtonInput {
  Button button;
  ButtonEvent event;
  double time;
};

class Runner {
 public:
  explicit Runner(const Config& config)
      : machine_(config.hold_s, config.upright_deg * kToRad, config.upright_gyro_dps * kToRad),
        low_state_(booster::robot::b1::kTopicLowState,
                   [this](const void* data) { onLowState(*static_cast<const LowState*>(data)); }),
        buttons_(config.button_topic, [this](const void* data) { onButton(*static_cast<const ButtonEventMsg*>(data)); }),
        commands_(booster::robot::b1::kTopicJointCtrl) {
    client_.Init();
    commands_.InitChannel();
    low_state_.InitChannel();
    buttons_.InitChannel();

    // 여기까지 SDK가 만든 수신 스레드는 5번 코어를 쓴다. 이제부터 만드는 스레드는 0~3번을 쓴다.
    useCores(kOtherCores);
    outputs_ = std::make_unique<Outputs>(config);
    outputs_->show(MotionState::kEmergency);
    control_ = std::thread([this] { controlLoop(); });
  }

  void run() {
    logLine("모션 프로그램 시작");
    double next_report = now() + 5.0;
    while (!g_stop) {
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
    if (readMode(client_).value_or(mode_) == RobotMode::kCustom) changeToDamping(client_);
    finished_ = true;
    control_.join();
    outputs_.reset();
    logLine("모션 프로그램 끝");
    usleep(200000);  // LED 요청이 나갈 시간
  }

 private:
  void onLowState(const LowState& message) {
    const auto& motors = message.motor_state_serial();
    const auto& imu = message.imu_state();
    Measured m;
    bool ok = motors.size() == kJointCount;
    for (std::size_t i = 0; ok && i < kJointCount; ++i) {
      m.q[i] = motors[i].q();
      ok = std::isfinite(m.q[i]);
    }
    m.roll = imu.rpy()[0];
    m.pitch = imu.rpy()[1];
    m.gyro = imu.gyro();
    ok = ok && std::isfinite(m.roll) && std::isfinite(m.pitch) &&
         std::all_of(m.gyro.begin(), m.gyro.end(), [](float v) { return std::isfinite(v); });
    if (!ok) {
      ++bad_states_;
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    m.count = measured_.count + 1;
    measured_ = m;
    wake_.notify_one();
  }

  void onButton(const ButtonEventMsg& message) {
    if (message.button() < 0 || message.button() > 2) return;
    std::lock_guard<std::mutex> lock(mutex_);
    inputs_.push_back({static_cast<Button>(message.button()), static_cast<ButtonEvent>(message.event()), now()});
  }

  void updateMode() {
    if (const auto mode = readMode(client_)) {
      mode_ = *mode;
      mode_time_ = now();
    }
  }

  // 관절 상태를 받을 때마다 상태를 정하고 관절 명령을 한 번 보낸다.
  void controlLoop() {
    useCores({kControlCore});
    sched_param priority{};
    priority.sched_priority = kRealtimePriority;
    if (const int error = pthread_setschedparam(pthread_self(), SCHED_FIFO, &priority)) {
      logLine("주의: 관절 제어의 우선순위를 높이지 못했습니다 (%s). 그대로 계속합니다.", std::strerror(error));
    }

    LowCmd message;
    message.cmd_type(booster_interface::msg::CmdType::SERIAL);
    message.motor_cmd().resize(kJointCount);
    MotionState shown = MotionState::kEmergency;
    unsigned long seen = 0;
    double last_write = 0;

    while (!finished_) {
      Measured m;
      std::vector<ButtonInput> inputs;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        wake_.wait_for(lock, kLowStateTimeout, [&] { return measured_.count != seen; });
        m = measured_;
        inputs.swap(inputs_);
      }
      Sensors sensors;
      sensors.low_state_ok = m.count != seen;
      sensors.mode = now() - mode_time_ < kModeTimeout ? mode_.load() : RobotMode::kUnknown;
      sensors.roll = m.roll;
      sensors.pitch = m.pitch;
      sensors.gyro = m.gyro;
      seen = m.count;

      for (const auto& input : inputs) machine_.onButton(input.button, input.event, input.time);
      const MotionState state = stopping_ ? MotionState::kEmergency : machine_.update(sensors, now());
      if (state != shown) {
        outputs_->show(state);
        shown = state;
      }
      if (m.count == 0) continue;  // 관절 각도를 모르는 동안에는 명령을 보내지 않는다

      send(limpCommand(m.q), &message);  // 1단계: 어떤 상태에서도 힘을 주지 않는다
      const double t = now();
      if (last_write > 0 && t - last_write > longest_gap_) longest_gap_ = t - last_write;
      last_write = t;
      ++writes_;
    }
  }

  void send(const JointCommand& command, LowCmd* message) {
    for (std::size_t i = 0; i < kJointCount; ++i) {
      auto& motor = message->motor_cmd()[i];
      motor.q(command.q[i]);
      motor.kp(command.kp[i]);
      motor.kd(command.kd[i]);
      motor.weight(0.f);  // 우리 로봇에서 돌던 booster_deploy와 같다
    }
    commands_.Write(message);
  }

  void report(double seconds) {
    const int writes = writes_.exchange(0), bad = bad_states_.exchange(0);
    logLine("관절 명령 %.0f Hz, 가장 긴 간격 %.1f ms", writes / seconds, longest_gap_.exchange(0.0) * 1000);
    if (writes == 0) logLine("주의: 관절 상태(rt/low_state)가 들어오지 않습니다.");
    if (bad > 0) logLine("주의: 잘못된 관절 상태 %d개를 버렸습니다.", bad);
  }

  MotionStateMachine machine_;  // 제어 스레드만 쓴다
  std::unique_ptr<Outputs> outputs_;

  std::mutex mutex_;
  std::condition_variable wake_;
  Measured measured_;
  std::vector<ButtonInput> inputs_;

  std::atomic<RobotMode> mode_{RobotMode::kUnknown};
  std::atomic<double> mode_time_{0.0};
  std::atomic<bool> stopping_{false}, finished_{false};
  std::atomic<int> writes_{0}, bad_states_{0};
  std::atomic<double> longest_gap_{0.0};

  B1LocoClient client_;
  ChannelSubscriber<LowState> low_state_;
  ChannelSubscriber<ButtonEventMsg> buttons_;
  ChannelPublisher<LowCmd> commands_;
  std::thread control_;
};

}  // namespace

int main() {
  const Config config = loadConfig();
  std::signal(SIGPIPE, SIG_IGN);  // ssh가 끊겨 출력이 실패해도 DAMP로 바꾸기 전에 죽지 않는다
  for (int signal : {SIGINT, SIGTERM, SIGHUP}) std::signal(signal, [](int) { g_stop = true; });

  useCores({kReceiveCore});
  ChannelFactory::Instance()->Init(0, config.network);
  Runner runner(config);
  runner.run();
  std::fflush(stdout);
  _exit(0);  // SDK 정리 과정에서 멈추지 않도록 바로 끝낸다
}
