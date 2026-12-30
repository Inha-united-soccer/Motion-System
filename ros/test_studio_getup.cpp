#include "motion/runner.h"
#include "ros/recovery_report.h"
#include "ros/operator_buttons.h"
#include "robot/input_validation.h"
#include "robot/goal_message.h"
#include "tests/check.h"

// 테스트 입력 장치가 ROS 송신자와 같이 누름·유지·해제 이벤트를 준다.
struct StudioGetUpTest {
  static constexpr auto status = &Runner::sensorStatus;
  OperatorButtons buttons;
  void standSignal(double t) { buttons.receive(runner.machine_, 1, t); }
  void releaseIfStale(double t) { buttons.expire(runner.machine_, t); }
  Runner runner;
  Runner::Measured measured;
  Runner::Received received;
  Sensors sensors;
  int ms = 0;

  explicit StudioGetUpTest(const Config& config = loadConfig()) : runner(config) {
    sensors.mode = RobotMode::kPrepare;
    sensors.low_state_ok = true;
    tick();
    CHECK(runner.shown_ == MotionState::kEmergency);
    sensors.mode = RobotMode::kCustom;
    CHECK(tick() == MotionState::kLimp);
  }

  MotionState tick(int dt = 2) {
    ms += dt;
    ++measured.count;
    CHECK(runner.controlStep(measured, received, sensors, ms / 1000.).has_value());
    if (runner.shown_ == MotionState::kLimp && !runner.commander_.prepareReady()) runner.loadPrepare();
    return runner.shown_;
  }

  void press(uint8_t key, MotionState target) {
    for (int i = 0; i < 50 && runner.shown_ != target; ++i) {
      buttons.receive(runner.machine_, key, ms / 1000.);
      tick(50);
    }
    CHECK(runner.shown_ == target);
    buttons.receive(runner.machine_, key - 1, ms / 1000.);
  }

  void walk() {
    for (int i = 0; i < 110; ++i) CHECK(tick(20) == MotionState::kLimp);
    press(1, MotionState::kPrepare);
    press(3, MotionState::kPolicy);
    for (int i = 0; i < 70; ++i) tick(20);
    CHECK(runner.steps_ > 0 && !runner.policy_failed_);
    CHECK(runner.shown_ == MotionState::kPolicy);
  }

  void fall() {
    walk();
    measured.joints.pitch = 1.5f;
    for (int i = 0; i < 170; ++i) tick(20);
    CHECK(runner.shown_ == MotionState::kFallen);
  }

  void permission(bool assist) {
    fall();
    for (int i = 0; i < 50; ++i) CHECK(tick(20) == MotionState::kFallen);
    sensors.getup_allowed = assist;
    if (!assist) {
      received.topics.goal_getup = true;
      received.topics.goal_time = 0;
      CHECK(tick() == MotionState::kFallen);
      received.topics.goal_time = ms / 1000.;
    }
    CHECK(tick() == MotionState::kGetUp);
    CHECK(runner.getup_steps_ == 1);
  }

  void retries(int limit) {
    permission(true);
    const auto steps = runner.steps_;
    for (int i = 0; i < 1200 && runner.shown_ != MotionState::kLimp; ++i) tick(40);
    CHECK(runner.shown_ == MotionState::kLimp && runner.steps_ == steps);
    CHECK(runner.getup_starts_ == limit && runner.getup_fails_ == limit);
    CHECK(runner.getup_steps_ == 150UL * limit);
  }

  void command(bool kick) {
    walk();
    received.topics.goal_time = ms / 1000.;
    received.topics.goal_x = 1.f;
    received.topics.goal_kick = kick;
    for (int i = 0; i < 5; ++i) tick(10);
    CHECK(runner.last_goal_.kick == kick && runner.last_goal_.x == (kick ? 0.f : 1.f));
    for (int i = 0; i < 60; ++i) tick(10);
    CHECK(!runner.last_goal_.kick && runner.last_goal_.x == 0.f);
    sensors.low_state_ok = false;
    CHECK(tick() == MotionState::kEmergency);
  }
};

int main() {
  // 기기가 보낸 표본이 하나 손상돼도 마지막 유효 표본 시각을 갱신하지 않는다.
  CHECK(StudioGetUpTest::status(false, 12, 0, 0, RobotMode::kCustom, .099).low_state_ok);
  CHECK(!StudioGetUpTest::status(false, 12, 0, 0, RobotMode::kCustom, .1).low_state_ok);
  CHECK(StudioGetUpTest::status(true, 12, 1.99, 0, RobotMode::kCustom, 2.).mode == RobotMode::kUnknown);
  StudioGetUpTest interrupted;
  interrupted.standSignal(0.);
  interrupted.releaseIfStale(.21);
  interrupted.standSignal(2.5);
  CHECK(interrupted.tick(2500) == MotionState::kLimp);
  GoalMessage incoming;
  CHECK(decodeGoal(1e100, 0, 0, 0, 0, &incoming));
  CHECK(motion_input::narrow(incoming.x) == std::numeric_limits<float>::max());
  CHECK(!decodeGoal(0, 0, NAN, 0, 0, &incoming) && incoming.x == 1e100);
  JointState joint;
  CHECK(motion_input::validState(joint));
  joint.gyro[1] = NAN;
  CHECK(!motion_input::validState(joint));
  StudioGetUpTest{}.permission(false);
  Config absent = loadConfig();
  absent.getup_file = "models/nonexistent_fault_fixture.onnx";
  StudioGetUpTest unavailable(absent);
  unavailable.fall();
  unavailable.sensors.getup_allowed = true;
  for (int i = 0; i < 50; ++i) CHECK(unavailable.tick(20) == MotionState::kFallen);

  StudioGetUpTest{}.retries(3);
  Config limited = loadConfig();
  limited.getup_max_tries = 1;
  StudioGetUpTest{limited}.retries(1);
  for (bool kick : {false, true}) StudioGetUpTest{}.command(kick);
}
