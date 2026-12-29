#include "ros/sim_time.h"
#include "check.h"

namespace {
bool failed(SimTime& clock, int64_t ns) {
  try {
    clock.observe(ns);
    return false;
  } catch (const std::runtime_error&) {
    return true;
  }
}
}

int main() {
  SimTime clock;
  CHECK(!clock.sample());  // /clock을 아직 받지 않았다
  constexpr int64_t start = 1'000'000'000;
  clock.observe(start);
  clock.mode();
  CHECK(clock.sample());
  clock.activate();
  clock.startPolicy();
  CHECK(clock.policyDue());
  for (int k = 0; k < 1000; ++k) {
    clock.observe(start);
    CHECK(!clock.sample());
    CHECK(!clock.policyDue());
  }
  CHECK(clock.steps == 1 && clock.missed == 0);
  for (int k = 1; k <= 500; ++k) {
    clock.observe(start + k * 2'000'000LL);
    CHECK(clock.sample());
    CHECK(clock.policyDue() == (k % 10 == 0));
  }
  CHECK(clock.steps == 51 && clock.missed == 0);
  clock.observe(2 * start + 62'000'000);
  CHECK(clock.sample() && clock.policyDue());
  CHECK(clock.missed == 2 && clock.steps == 52 && !clock.policyDue());
  CHECK(clock.max_gap == 62'000'000);
  CHECK(failed(clock, 2 * start + 61'999'999));  // 1 ns만 되돌아가도 재시작이 필요하다
  CHECK(!failed(clock, 2 * start + 161'999'999));
  CHECK(failed(clock, 2 * start + 162'000'000));

  SimTime no_mode;
  no_mode.observe(start);
  no_mode.mode();
  CHECK(no_mode.sample());
  no_mode.activate();
  for (int i = 1; i < 40; ++i) {
    no_mode.observe(start + i * 50'000'000LL);
    CHECK(no_mode.sample());
  }
  CHECK(failed(no_mode, start + SimTime::kModeTimeout));

  SimTime startup;
  startup.observe(start);
  startup.mode();
  startup.request();
  CHECK(startup.sample());
  startup.firstLimp();
  CHECK(!startup.sample() && !startup.active());
  CHECK(!failed(startup, start + 334'060'000));
  CHECK(startup.sample());
  startup.activate();
  CHECK(startup.active() && startup.max_gap == 0);
  CHECK(failed(startup, start + 434'060'000));
  SimTime no_feedback;
  no_feedback.observe(start);
  no_feedback.mode();
  CHECK(no_feedback.sample());
  no_feedback.firstLimp();
  CHECK(failed(no_feedback, start + SimTime::kFirstFeedbackTimeout));

  SimTime no_reply;
  no_reply.observe(start);
  no_reply.request();
  CHECK(!failed(no_reply, start + SimTime::kModeTimeout - 1));
  CHECK(failed(no_reply, start + SimTime::kModeTimeout));
}
