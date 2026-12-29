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
  startup.limpPublished();
  CHECK(!startup.sample());  // 첫 쓰기 중 대기하던 표본
  startup.observe(start + 336'000'000);
  CHECK(!startup.sample() && !startup.sample());
  CHECK(!startup.active());  // 같은 시각에 들어온 표본은 중복이다
  startup.observe(start + 446'000'000);
  CHECK(!startup.sample());  // 적체된 시계가 뒤늦게 따라잡은 경우 한 번 더 확인
  startup.observe(start + 448'000'000);
  CHECK(startup.sample() && startup.initialGap() == 448'000'000);
  startup.activate();
  CHECK(startup.active() && startup.max_gap == 0);
  CHECK(failed(startup, start + 548'000'000));
  SimTime no_feedback;
  no_feedback.observe(start);
  no_feedback.mode();
  CHECK(no_feedback.sample());
  no_feedback.firstLimp();
  no_feedback.observe(start + 490'000'000);
  no_feedback.limpPublished();
  no_feedback.observe(start + 498'000'000);
  CHECK(!no_feedback.sample());
  CHECK(failed(no_feedback, start + SimTime::kFirstFeedbackTimeout));

  // 관절 표본을 건너뛰어도 시뮬레이션 시각으로 자세 유지 시간을 잰다.
  SimTime rise;
  rise.observe(start);
  rise.startGetUp(3.0, 0.4);
  CHECK(rise.getUpDue());
  rise.getUpResult(true, true);
  CHECK(!rise.getUpDue() && !rise.getup_done);
  rise.observe(start + 300'000'000);
  CHECK(rise.getUpDue());
  rise.getUpResult(true, false);
  rise.observe(start + 340'000'000);
  CHECK(rise.getUpDue());
  rise.getUpResult(true, true);
  rise.observe(start + 720'000'000);
  CHECK(rise.getUpDue());
  rise.getUpResult(true, true);
  CHECK(!rise.getup_done);
  rise.observe(start + 740'000'000);
  CHECK(rise.getUpDue());
  rise.getUpResult(true, true);
  CHECK(rise.getup_done && !rise.getUpExpired());
  CHECK(rise.getup_steps == 5 && rise.getup_missed == 33 && !rise.getUpDue());
  CHECK(rise.steps == 0 && rise.missed == 0);

  rise.startGetUp(3.0, 0.4);
  CHECK(rise.getUpDue() && !rise.getup_done);
  rise.getUpResult(false, false);
  CHECK(rise.getup_failed);
  rise.startGetUp(3.0, 0.4);
  CHECK(!rise.getup_failed && !rise.getUpExpired());
  rise.observe(start + 3'740'000'000);
  CHECK(rise.getUpExpired());
  CHECK(rise.getup_missed == 33 + 150);
  rise.observe(start + 3'838'000'000);
  CHECK(rise.getUpExpired() && !rise.getUpDue() && rise.getup_missed == 33 + 150);

  SimTime no_reply;
  no_reply.observe(start);
  no_reply.request();
  CHECK(!failed(no_reply, start + SimTime::kModeTimeout - 1));
  CHECK(failed(no_reply, start + SimTime::kModeTimeout));
}
