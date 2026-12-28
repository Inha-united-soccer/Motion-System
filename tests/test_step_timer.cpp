#include "motion/step_timer.h"
#include "check.h"
int main() {
  // 20 ms마다 한 번
  { StepTimer t(0.02); t.start(10.0); int steps = 0;
    for (int k = 0; k <= 505; ++k) steps += t.due(10.0 + 0.002 * k);  // 1.01초 동안 2 ms마다 물어본다
    CHECK(steps == 51); }
  { StepTimer t(0.02); t.start(0); CHECK(t.due(0)); CHECK(!t.due(0.002) && !t.due(0.018)); CHECK(t.due(0.0201)); }
  // 조금 늦어도(10 ms 이하) 시계는 그대로 간다: 평균이 50 Hz로 유지된다
  { StepTimer t(0.02); t.start(0); t.due(0); CHECK(t.due(0.026)); CHECK(!t.due(0.038)); CHECK(t.due(0.040)); }
  // 검토 M4: 많이 늦으면(10 ms 초과) 그때부터 다시 센다. 바로 뒤에 한 번 더 돌지 않는다
  { StepTimer t(0.02); t.start(0); t.due(0); CHECK(t.due(0.058));           // 관절 상태가 38 ms 끊겼다 다시 옴
    CHECK(!t.due(0.060) && !t.due(0.076)); CHECK(t.due(0.0781)); }
  { StepTimer t(0.02); t.start(0); t.due(0); CHECK(t.due(0.100)); CHECK(!t.due(0.102) && !t.due(0.118)); CHECK(t.due(0.1201)); }
  // start()를 다시 부르면 그 시각부터
  { StepTimer t(0.02); t.start(0); t.due(0); t.start(5.0); CHECK(t.due(5.0) && !t.due(5.01)); }
}
