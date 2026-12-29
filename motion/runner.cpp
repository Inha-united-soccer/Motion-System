#include "motion/runner.h"

#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>

#ifndef INHA_ROS_SIM
#include "common/cpu.h"
#endif
#include "common/log.h"

namespace {

constexpr float kToRad = static_cast<float>(M_PI) / 180.f;
#ifndef INHA_ROS_SIM
constexpr auto kTick = std::chrono::milliseconds(20);  // 관절 상태가 안 와도 이 간격으로는 명령을 보낸다
constexpr double kJointStateLost = 0.1;                // 관절 상태가 이만큼(초) 안 오면 끊긴 것으로 보고 힘을 뺀다
constexpr double kModeTimeout = 2.0;                   // 모드를 이만큼(초) 못 읽으면 모르는 것으로 본다
constexpr int kRealtimePriority = 20;
#endif

// 설정 파일의 값을 상태 규칙이 쓰는 단위(rad, 초)로 옮긴다.
StateSettings stateSettings(const Config& config) {
  StateSettings s;
  s.hold_s = config.hold_s;
  s.upright_rad = config.upright_deg * kToRad;
  s.upright_gyro = config.upright_gyro_dps * kToRad;
  s.fall_angle_rad = config.fall_angle_deg * kToRad;
  s.fall_confirm_s = config.fall_confirm_s;
  s.fall_hold_s = config.fall_hold_s;
  s.getup_still_gyro = config.getup_still_gyro_dps * kToRad;
  s.getup_still_s = config.getup_still_s;
  s.getup_max_tries = config.getup_max_tries;
  s.fallen_upright_s = config.fallen_upright_s;
  return s;
}

// 설정 파일의 일어나기 값을 일어나기 정책이 쓰는 단위(rad, 초)로 옮긴다.
GetUpSettings getUpSettings(const Config& config) {
  GetUpSettings s;
  s.done_tilt_rad = config.getup_done_tilt_deg * kToRad;
  s.done_leg_rad = config.getup_done_leg_deg * kToRad;
  s.done_hold_s = config.getup_done_hold_s;
  s.timeout_s = config.getup_timeout_s;
  return s;
}

// 설정 파일의 조이스틱 값을 명령 고르기 규칙으로 옮긴다.
CommandSettings commandSettings(const Config& config) {
  CommandSettings s;
  s.deadzone = config.joy_deadzone;
  s.kick_deadzone = config.joy_kick_deadzone;
  s.max_x = config.joy_max_x;
  s.max_y = config.joy_max_y;
  s.max_theta = config.joy_max_theta;
  s.kick_button = config.joy_kick_button;
  s.timeout_s = config.command_timeout_s;
  return s;
}

}  // namespace

void Runner::initializePolicy() {
  commander_.setPolicyBlend(config_.policy_blend_s);
  commander_.setGetUp(&getup_);

  // 정책 파일은 여기서 한 번 읽는다. 읽지 못해도 계속 켜 두고, WALK만 듣지 않는다.
  std::string error;
  model_ = OnnxModel::load(config_.policy_file, kPolicyInputs, kPolicyOutputs, &error);
  if (model_) {
    logLine("정책 파일을 읽었습니다: %s", config_.policy_file.c_str());
  } else {
    logLine("주의: 정책 파일을 읽지 못해 WALK가 동작하지 않습니다. %s", error.c_str());
  }
  // 일어나기 정책 파일도 한 번 읽는다. 읽지 못해도 계속 켜 두고, 넘어진 뒤 일어나지만 않는다.
  getup_model_ = OnnxModel::load(config_.getup_file, kGetUpInputs, kGetUpOutputs, &error);
  if (getup_model_) {
    logLine("일어나기 정책 파일을 읽었습니다: %s", config_.getup_file.c_str());
  } else {
    logLine("주의: 일어나기 정책 파일을 읽지 못해 넘어진 뒤 일어나지 않습니다. %s", error.c_str());
  }
}

#ifdef INHA_ROS_SIM
Runner::Runner(const Config& config)
    : config_(config),
      machine_(stateSettings(config)),
      command_source_(commandSettings(config)),
      policy_([this](const float* input, float* output) { return model_ && model_->run(input, output); }),
      getup_([this](const float* input, float* output) { return getup_model_ && getup_model_->run(input, output); },
             getUpSettings(config)) {
  initializePolicy();
  if (!model_) throw std::runtime_error("Cannot load the simulated walk_kick model");
  if (!getup_model_) throw std::runtime_error("Cannot load the simulated standup model");
  loadPrepare();
  if (!commander_.prepareReady()) throw std::runtime_error("Missing simulated prepare pose");
}
#else
Runner::Runner(const Config& config, const TopicNames& topics)
    : config_(config),
      machine_(stateSettings(config)),
      command_source_(commandSettings(config)),
      policy_([this](const float* input, float* output) { return model_ && model_->run(input, output); }),
      getup_([this](const float* input, float* output) { return getup_model_ && getup_model_->run(input, output); },
             getUpSettings(config)),
      joint_states_([this](const JointState* state) { onJointState(state); }),
      buttons_(config.button_topic, [this](int button, int event) { onButton(button, event); }) {
  // 여기까지 만들어진 수신 스레드(관절 상태, 버튼)는 5번 코어를 쓴다. 이제부터 만드는 것은 0~3번을 쓴다.
  useCores(kOtherCores);
  initializePolicy();

  // 조이스틱과 토픽. 받은 값과 시각만 적어 두고, 제어 스레드가 깨어날 때 가져간다.
  joystick_ = std::make_unique<JoystickListener>(topics.joystick, [this](const Joystick& joystick) {
    std::lock_guard<std::mutex> lock(mutex_);
    received_.joystick = joystick;
  });
  TopicListener::Handlers handlers;
  handlers.ball = [this](float x, float y, float confidence) {
    if (confidence < kBallMinConfidence) return;  // 확실하지 않은 공은 버린다
    std::lock_guard<std::mutex> lock(mutex_);
    received_.ball_x = x;
    received_.ball_y = y;
    received_.ball_time = now();
  };
  handlers.goal = [this](float x, float y, float theta, bool kick, bool getup) {  // 걷기와 킥, 일어나기 허락이 한 토픽으로 온다
    std::lock_guard<std::mutex> lock(mutex_);
    received_.topics.goal_x = x;
    received_.topics.goal_y = y;
    received_.topics.goal_theta = theta;
    received_.topics.goal_kick = kick;
    received_.topics.goal_getup = getup;
    received_.topics.goal_time = now();
  };
  handlers.head = [this](float, float pitch, float yaw) {  // y는 pitch, z는 yaw
    std::lock_guard<std::mutex> lock(mutex_);
    received_.head_pitch = pitch;
    received_.head_yaw = yaw;
    received_.head_time = now();
  };
  topics_ = std::make_unique<TopicListener>(topics, handlers);

  indicator_ = std::make_unique<StateIndicator>(config);
  indicator_->show(MotionState::kEmergency);
  control_ = std::thread([this] { controlLoop(); });
}

void Runner::run(const std::atomic<bool>& stop) {
  logLine("모션 프로그램 시작");
  double next_report = now() + 5.0;
  while (!stop) {
    updateMode();
    reportChanges();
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

  unsigned long seen = 0;
  double last_state = 0, last_send = 0;

  while (!finished_) {
    Measured m;
    std::vector<ButtonInput> inputs;
    Received received;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      wake_.wait_for(lock, kTick, [&] { return measured_.count != seen; });
      m = measured_;
      inputs.swap(inputs_);
      received = received_;
    }
    const double t = now();
    const bool fresh = m.count != seen;  // 이번에 새 관절 상태를 받았다
    if (fresh) last_state = t;
    seen = m.count;

    Sensors sensors;
    sensors.low_state_ok = m.count != 0 && t - last_state < kJointStateLost;
    sensors.fresh = fresh;
    sensors.mode = t - mode_time_ < kModeTimeout ? mode_.load() : RobotMode::kUnknown;
    for (const auto& input : inputs) machine_.onButton(input.button, input.event, input.time);
    const auto previous = shown_;
    const auto command = controlStep(m, received, sensors, t);
    if (!command) continue;
    commands_.send(*command);
    if (last_send > 0 && t - last_send > longest_gap_) longest_gap_ = t - last_send;
    last_send = t;
    ++writes_;

    // 준비 자세 값은 힘 없는 명령을 먼저 보낸 뒤에 읽는다. 파일을 읽는 동안 앞 상태의 힘이 남아 있지 않게 한다.
    if (previous != shown_ && shown_ == MotionState::kLimp) loadPrepare();
  }
}

#endif

// 실물은 수신 스레드의 스냅샷으로, 가상 로봇은 /clock이 전진한 새 표본으로 여기 들어온다.
std::optional<JointCommand> Runner::controlStep(const Measured& m, const Received& received, Sensors sensors, double t) {
  // 준비 자세는 방금 받은 각도에서 출발해야 튀지 않는다. 그래서 새 상태를 받은 때에만 STAND를 받아 준다.
  sensors.prepare_ready = sensors.fresh && commander_.prepareReady();
  sensors.policy_ready = model_ != nullptr;
  sensors.policy_failed = policy_failed_;
  policy_failed_ = false;
  sensors.roll = m.joints.roll;
  sensors.pitch = m.joints.pitch;
  sensors.gyro = m.joints.gyro;
  // 일어나기 신호. rb를 누른 순간을 놓치지 않으려고 매번 본다. 넘어져 누운 상태에서만 쓰인다(motion/motion_state).
  const GetUpSignal signal = command_source_.getUpSignal(received.joystick, received.topics, t);
  sensors.getup_ready = getup_model_ != nullptr;
  sensors.getup_allowed = signal.allowed;
  sensors.getup_pressed = signal.pressed;
  // 이번 시도를 시작한 뒤의 결과만 넘긴다. 앞 시도의 "다 일어남"이 남아 있으면 시작하자마자 걷기로 넘어가 버린다.
#ifdef INHA_ROS_SIM
  // Studio 선수의 BT가 허락을 보내기 전까지 넘어져 누운 상태에서만 허락을 대신한다.
  if (studio_auto_getup_ && shown_ == MotionState::kFallen) sensors.getup_allowed = true;
  sensors.getup_done = getup_started_ && sim_.getup_done;
  sensors.getup_failed = getup_started_ && (sim_.getup_failed || sim_.getUpExpired());
#else
  sensors.getup_done = getup_started_ && getup_.done();
  sensors.getup_failed = getup_started_ && getup_.failed();
#endif

#ifdef INHA_ROS_SIM
  // 시작 지지대 위에서만 버튼을 대신 누른다. 첫 정책 진입 뒤에는 넘어져도 다시 누르지 않는다.
  if (startup_ && (shown_ == MotionState::kLimp || shown_ == MotionState::kPrepare))
    machine_.onButton(shown_ == MotionState::kLimp ? Button::kStand : Button::kWalk, ButtonEvent::kLongPressHold, t);
  const auto state = machine_.update(sensors, t);
#else
  const MotionState state = stopping_ ? MotionState::kEmergency : machine_.update(sensors, t);
#endif
  if (state != shown_) {
    commander_.enter(state, m.joints.q, t);
#ifdef INHA_ROS_SIM
    if (state == MotionState::kPolicy) startup_ = false;
    if (startup_ && (state == MotionState::kLimp || state == MotionState::kPrepare)) {
      machine_.onButton(state == MotionState::kLimp ? Button::kStand : Button::kWalk, ButtonEvent::kPressDown, t);
    }
#else
    indicator_->show(state);
#endif
    if (state == MotionState::kFall) {
      fall_roll_ = m.joints.roll;
      fall_pitch_ = m.joints.pitch;
      ++falls_;
    }
    if (shown_ == MotionState::kGetUp && getup_started_) {  // 일어나기가 끝났다: 걷기로 넘어갔거나, 실패해 다시 힘을 뺀다
      getup_seconds_ = t - getup_since_;
      getup_tilt_ = getup_.lastTilt();
      getup_gyro_ = getup_.lastGyro();
      getup_leg_ = getup_.lastLegError();
      const int rows = getup_.traceCount();
      for (int i = 0; i < rows; ++i) {
        const GetUpTraceRow& r = getup_.trace(i);
        const float values[7] = {r.tilt, r.leg, r.gyro_min, r.gyro_max, r.gyro_at_max[0], r.gyro_at_max[1], r.gyro_at_max[2]};
        for (int k = 0; k < 7; ++k) getup_trace_[i * 7 + k] = values[k];
      }
      getup_trace_count_ = rows;
      if (state == MotionState::kPolicy) ++getup_ends_;
      if (state == MotionState::kFall) ++getup_fails_;
    }
    // 몇 번째 시도인지는 넘어짐 ↔ 넘어져 누움 ↔ 일어나기를 오가는 동안에만 이어 센다 (motion_state와 같다).
    getup_started_ = false;
    if (state == MotionState::kGetUp) {
      getup_try_ = getup_try_ + 1;
      ++getup_starts_;
      // 일어나기에 들어온 바로 그 순간에 새 시도를 시작한다. 뒤로 미루면 그 사이에 앞 시도의 목표로 명령이 나간다.
      getup_.start();
#ifdef INHA_ROS_SIM
      sim_.startGetUp(config_.getup_timeout_s, config_.getup_done_hold_s);
#else
      getup_timer_.start(t);
#endif
      getup_since_ = t;
      getup_started_ = true;
    } else if (state != MotionState::kFall && state != MotionState::kFallen) {
      getup_try_ = 0;
    }
    policy_started_ = false;
    command_from_ = 0;
    kicking_ = false;
    shown_ = state;
  }
  if (m.count == 0) return std::nullopt;  // 관절 각도를 모르는 동안에는 명령을 보내지 않는다

  // 정책은 20 ms마다 한 번 돌린다(50 Hz). 그 사이에는 같은 목표를 500 Hz로 다시 보낸다.
  // 새 관절 상태를 받은 때에만 돌리므로, 관절 상태가 끊긴 동안에는 돌지 않는다.
  if (state == MotionState::kPolicy && sensors.fresh && commander_.policyRunning(t)) {
    if (!policy_started_) {
      policy_.start();
      command_source_.reset();  // 그 전에 누르고 있던 킥 버튼과 방향은 잊는다
#ifdef INHA_ROS_SIM
      sim_.startPolicy();
#else
      policy_timer_.start(t);
#endif
      policy_started_ = true;
    }
#ifdef INHA_ROS_SIM
    const bool due = sim_.policyDue();
#else
    const bool due = policy_timer_.due(t);
#endif
    if (due) policyStep(m, received, t);  // 밀려도 몰아서 돌리지 않는다 (motion/step_timer.h)
  }

  // 일어나기도 20 ms마다 한 번 돌린다. 그 사이에는 같은 목표로, 매번 새로 잰 각도에 맞춰 명령을 다시 만든다(motion/getup).
  if (state == MotionState::kGetUp && sensors.fresh) {
#ifdef INHA_ROS_SIM
    if (sim_.getUpDue()) getUpStep(m);
#else
    if (getup_timer_.due(t)) getUpStep(m);
#endif
  }

  return commander_.command(m.joints.q, m.joints.roll, m.joints.pitch, t);
}

// 정책을 한 번 돌린다: 명령을 고르고 → 정책 입력을 채우고 → 새 관절 목표를 받는다.
void Runner::policyStep(const Measured& m, const Received& received, double t) {
  PolicyInputs in;
  in.q = m.joints.q;
  in.dq = m.joints.dq;
  in.roll = m.joints.roll;
  in.pitch = m.joints.pitch;
  in.yaw = m.joints.yaw;
  in.gyro = m.joints.gyro;
  in.command = command_source_.choose(received.joystick, received.topics, m.joints.yaw, t);
#ifdef INHA_ROS_SIM
  last_goal_ = in.command;
  if (in.command.kick) ++kick_ticks_;
#endif
  in.ball_x = received.ball_x;
  in.ball_y = received.ball_y;
  if (received.ball_time >= 0) in.ball_age_s = t - received.ball_time;
  in.head_pitch = received.head_pitch;
  in.head_yaw = received.head_yaw;
  if (received.head_time >= 0) in.head_age_s = t - received.head_time;
  in.head_timeout_s = config_.head_timeout_s;

  const double started = now();
  const auto target = policy_.step(in);
  const double cost = now() - started;
  if (target) {
    commander_.setPolicyTarget(*target);
  } else {
    policy_failed_ = true;  // 다음 번 상태 판단에서 힘 없음이 된다
    ++policy_failures_;
  }

  // 로그에 쓸 것을 적어 둔다.
  if (cost > policy_cost_) policy_cost_ = cost;
  if (last_policy_ > 0 && t - last_policy_ < 1.0) {  // 정책을 새로 시작한 직후의 긴 간격은 세지 않는다
    ++policy_intervals_;
    policy_span_ = policy_span_ + (t - last_policy_);
    if (t - last_policy_ > policy_gap_) policy_gap_ = t - last_policy_;
  }
  last_policy_ = t;
  command_from_ = static_cast<int>(command_source_.source());
  kicking_ = policy_.kicking();
}

// 일어나기 정책을 한 번 돌린다. 계산이 실패하면 GetUp이 실패로 기억하고, 다음 번 상태 판단에서 힘을 뺀다.
void Runner::getUpStep(const Measured& m) {
  GetUpInputs in;
  in.q = m.joints.q;
  in.dq = m.joints.dq;
  in.roll = m.joints.roll;
  in.pitch = m.joints.pitch;
  in.gyro = m.joints.gyro;
#ifdef INHA_ROS_SIM
  // 계산 성공 여부만 쓴다. 실행 횟수로 재는 실물의 완료와 실패 판정은 쓰지 않는다.
  const bool success = getup_.step(in);
  sim_.getUpResult(success, getup_.upright());
#else
  getup_.step(in);
#endif
}

// 준비 자세 값을 파일에서 다시 읽는다. 힘 없음에 들어올 때마다 부르므로, 값을 고친 뒤 프로그램을 다시 켜지 않아도 된다.
// 힘 없는 명령을 보낸 뒤에 부른다. 그래서 파일을 읽느라 다음 명령이 잠깐 늦어도 괜찮다.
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

#ifndef INHA_ROS_SIM
// 방금 끝난 일어나기의 기록을 쓴다. 로봇에서 일어나는 동안 몸이 어떻게 움직였는지(특히 일어선 뒤의 떨림) 보려는 것이다.
void Runner::reportGetUpTrace() {
  const int rows = std::min(getup_trace_count_.load(), kGetUpTraceMax);
  for (int i = 0; i < rows; ++i) {
    float v[7];
    for (int k = 0; k < 7; ++k) v[k] = getup_trace_[i * 7 + k].load() / kToRad;
    logLine("  %.1f초까지: 기울기 %.0f°, 다리 %.0f°, 각속도 %.0f~%.0f°/s (가장 클 때 x %.0f y %.0f z %.0f)", 0.2 * (i + 1), v[0], v[1], v[2],
            v[3], v[4], v[5], v[6]);
  }
}

void Runner::report(double seconds) {
  const int writes = writes_.exchange(0), bad = bad_states_.exchange(0);
  logLine("관절 명령 %.0f Hz, 가장 긴 간격 %.1f ms", writes / seconds, longest_gap_.exchange(0.0) * 1000);
  if (writes == 0) logLine("주의: 관절 상태(rt/low_state)가 들어오지 않습니다.");
  if (bad > 0) logLine("주의: 잘못된 관절 상태 %d개를 버렸습니다.", bad);

  const int intervals = policy_intervals_.exchange(0);
  const double span = policy_span_.exchange(0.0), gap = policy_gap_.exchange(0.0), cost = policy_cost_.exchange(0.0);
  if (intervals > 0 && span > 0) {
    logLine("정책 %.1f Hz, 가장 긴 간격 %.1f ms, 계산 최대 %.2f ms", intervals / span, gap * 1000, cost * 1000);
  }
}

// 제어 스레드가 적어 둔 변화를 로그에 쓴다. run()이 0.05초마다 부른다.
void Runner::reportChanges() {
  static int from = 0, failures = 0, falls = 0, getup_starts = 0, getup_ends = 0, getup_fails = 0;
  static bool kicking = false;
  static const char* const kFrom[] = {"없음 (0 0 0)", "조이스틱", "토픽"};

  const int now_from = command_from_;
  if (now_from != from) {
    logLine("명령: %s", kFrom[std::clamp(now_from, 0, 2)]);
    from = now_from;
  }
  const bool now_kicking = kicking_;
  if (now_kicking != kicking) {
    logLine(now_kicking ? "킥 시작" : "킥 끝");
    kicking = now_kicking;
  }
  const int now_failures = policy_failures_;
  if (now_failures != failures) {
    logLine("주의: 정책 계산이 실패해 힘을 뺍니다.");
    failures = now_failures;
  }
  const int now_starts = getup_starts_, now_ends = getup_ends_, now_fails = getup_fails_;
  if (now_starts != getup_starts) {
    logLine("일어나기 시작 (%d번째)", getup_try_.load());
    getup_starts = now_starts;
  }
  if (now_ends != getup_ends) {
    logLine("일어나기 끝 (%.1f초). 걷기 정책으로 넘깁니다. 끝날 때 기울기 %.0f°, 각속도 %.0f°/s, 다리 %.0f°", getup_seconds_.load(),
            getup_tilt_.load() / kToRad, getup_gyro_.load() / kToRad, getup_leg_.load() / kToRad);
    reportGetUpTrace();
    getup_ends = now_ends;
  }
  if (now_fails != getup_fails) {
    // 무엇이 모자랐는지 보이게 끝 상태를 같이 남긴다. 기준은 config/motion.cfg의 getup_done_* 값이다.
    logLine("일어나기 실패 (%.1f초). 힘을 뺍니다. 끝날 때 기울기 %.0f°, 각속도 %.0f°/s, 다리 %.0f° (기준: 기울기 %.0f°, 다리 %.0f°)",
            getup_seconds_.load(), getup_tilt_.load() / kToRad, getup_gyro_.load() / kToRad, getup_leg_.load() / kToRad,
            config_.getup_done_tilt_deg, config_.getup_done_leg_deg);
    reportGetUpTrace();
    getup_fails = now_fails;
  }
  const int now_falls = falls_;
  if (now_falls != falls) {
    constexpr float kToDeg = 180.f / static_cast<float>(M_PI);
    logLine("넘어짐: 좌우 %.0f° 앞뒤 %.0f°", fall_roll_.load() * kToDeg, fall_pitch_.load() * kToDeg);
    falls = now_falls;
  }
}
#endif
