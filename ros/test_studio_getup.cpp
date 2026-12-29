#include "motion/runner.h"
#include "tests/check.h"

#include <cstdint>

// Studio와 같은 Runner에 관절 표본만 공급한다. ROS 그래프와 장치 연결은 필요 없다.
struct StudioGetUpTest {
  Runner runner{loadConfig()};
  Runner::Measured measured;
  Runner::Received received;
  Sensors sensors;
  int64_t ms = 0;

  StudioGetUpTest() {
    sensors.mode = RobotMode::kPrepare;
    sensors.low_state_ok = true;
    runner.machine_.update(sensors, 0);
    sensors.mode = RobotMode::kCustom;
  }

  MotionState tick(int delta_ms = 2) {
    ms += delta_ms;
    auto& clock = runner.sim_;
    clock.observe(ms * 1'000'000);
    clock.mode();
    CHECK(clock.sample());
    if (!clock.active()) clock.activate();
    ++measured.count;
    CHECK(runner.controlStep(measured, received, sensors, clock.seconds()).has_value());
    return runner.shown_;
  }

  void fall() {
    for (int i = 0; i < 2850; ++i) tick();
    CHECK(runner.shown_ == MotionState::kPolicy);
    measured.joints.pitch = 1.5f;
    while (ms < 7800) tick();
    CHECK(runner.shown_ == MotionState::kFallen);
  }

  void timeout(int interval_ms) {
    fall();
    // 목표 토픽을 받지 않아도 누워서 0.5초 동안 움직임이 멈춰야 일어난다.
    measured.joints.gyro[0] = 1;
    for (int i = 0; i < 300; ++i) CHECK(tick() == MotionState::kFallen);
    measured.joints.gyro[0] = 0;
    while (ms < 8900) CHECK(tick() == MotionState::kFallen);
    while (ms < 8910 && runner.shown_ == MotionState::kFallen) tick();
    CHECK(runner.shown_ == MotionState::kGetUp);
    const auto start = ms;
    const auto walking = runner.sim_.steps;
    while (ms - start < 3000 && runner.shown_ == MotionState::kGetUp) tick(interval_ms);
    CHECK(runner.shown_ == MotionState::kFall);
    CHECK(ms - start >= 3000 && ms - start < 3000 + interval_ms);
    CHECK(runner.sim_.steps == walking && runner.sim_.missed == 0);
    if (interval_ms >= 20) CHECK(runner.sim_.getup_steps == uint64_t((3000 + interval_ms - 1) / interval_ms));
    if (interval_ms == 2) CHECK(runner.sim_.getup_steps == 150 && runner.sim_.getup_missed == 0);
    CHECK(runner.sim_.getup_steps + runner.sim_.getup_missed == 150);
    CHECK(!runner.sim_.getUpDue() && runner.sim_.getUpExpired());
    CHECK(runner.sim_.getup_steps + runner.sim_.getup_missed == 150);
    if (interval_ms == 40) CHECK(runner.sim_.getup_steps == 75 && runner.sim_.getup_missed == 75);
    if (interval_ms == 98) CHECK(runner.sim_.getup_steps == 31 && runner.sim_.getup_missed == 119);
  }

  void manual() {
    runner.studio_auto_getup_ = false;
    received.topics.goal_time = 0;
    received.topics.goal_getup = true;
    fall();
    while (ms < 9000) CHECK(tick() == MotionState::kFallen);
    received.topics.goal_time = runner.sim_.seconds();
    CHECK(tick() == MotionState::kGetUp);
    sensors.low_state_ok = false;
    CHECK(tick() == MotionState::kEmergency);
  }
};

int main() {
  for (int dt : {2, 40, 98}) StudioGetUpTest{}.timeout(dt);
  StudioGetUpTest{}.manual();
}
