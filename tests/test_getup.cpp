#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include "motion/getup.h"
#include "check.h"
static bool near(float a, float b, float tol = 1e-4f) { return std::fabs(a - b) < tol; }
static const float D = float(M_PI) / 180.f;
// 기준 자세 (GetUpEngine.cpp의 offsetFast, SDK 순서)
static const JointArray kOffset = {0, 0, 0, -1.4f, -0.4f, 0, 0, 1.4f, 0.4f, 0, -0.2f, 0, 0, 0.4f, -0.2f, 0, -0.2f, 0, 0, 0.4f, -0.2f, 0};

// 가짜 모델: 받은 입력을 적어 두고, 정해 둔 출력을 낸다.
struct Fake { std::array<float, 72> seen{}; std::array<float, 22> out{}; int calls = 0; bool ok = true; };
static GetUp make(Fake& f, const GetUpSettings& settings = {}) {
  return GetUp([&f](const float* in, float* out) {
    std::copy(in, in + 72, f.seen.begin()); std::copy(f.out.begin(), f.out.end(), out); ++f.calls; return f.ok; }, settings);
}
static GetUpInputs standing() { GetUpInputs in; in.q = kOffset; return in; }   // 똑바로, 멈춤, 다리가 기준 자세
static GetUpInputs lying() { GetUpInputs in; in.q = kOffset; in.pitch = 90 * D; return in; }

// tests/data/getup_reference.txt의 한 줄을 숫자로 읽는다.
static std::vector<float> numbers(std::istringstream& line) { std::vector<float> v; double x; while (line >> x) v.push_back(float(x)); return v; }

int main() {
  // 1. 기준 자료(scripts/getup_reference.py가 numpy로 따로 계산한 것)와 같다: 입력 72개, 목표, 보낼 각도
  { std::ifstream file("tests/data/getup_reference.txt"); CHECK(file.good());
    Fake f; GetUp g = make(f); std::string text; int steps = 0, commands = 0; bool have_fixed = false;
    while (std::getline(file, text)) {
      std::istringstream line(text); std::string kind; line >> kind; const std::vector<float> v = numbers(line);
      if (kind == "start") { g.start();
      } else if (kind == "step") { CHECK(v.size() == 165);
        GetUpInputs in; std::copy(v.begin(), v.begin() + 22, in.q.begin()); std::copy(v.begin() + 22, v.begin() + 44, in.dq.begin());
        in.roll = v[44]; in.pitch = v[45]; std::copy(v.begin() + 46, v.begin() + 49, in.gyro.begin());
        std::copy(v.begin() + 121, v.begin() + 143, f.out.begin());           // 자르기 전 출력
        CHECK(g.step(in));
        for (int i = 0; i < 72; ++i) CHECK(near(f.seen[i], v[49 + i]));       // 입력의 순서, 배율, 자르기
        ++steps;
      } else if (kind == "cmd") { CHECK(v.size() == 44);
        JointArray measured; std::copy(v.begin(), v.begin() + 22, measured.begin());
        const JointCommand c = g.command(measured);
        for (int i = 0; i < 22; ++i) CHECK(near(c.q[i], v[22 + i]));
        ++commands;
      } else if (kind == "fixed") { have_fixed = v.size() == 22; }
    }
    CHECK(steps == 15 && commands == 30 && have_fixed); }

  // 2. 게인(low)과 최대 토크. 측정각 0에서 목표가 +3 rad이면 최대 토크 ÷ kp까지만 간다
  { Fake f; f.out.fill(3.f); GetUp g = make(f); g.start(); GetUpInputs in; CHECK(g.step(in));   // q 0 + 출력 3 = 목표 3 (범위 안인 관절만 본다)
    const JointCommand c = g.command(JointArray{});
    CHECK(c.kp[0] == 10 && c.kp[1] == 10 && c.kp[2] == 20 && c.kp[9] == 20 && c.kp[10] == 40 && c.kp[13] == 40 && c.kp[14] == 30 && c.kp[15] == 30 && c.kp[21] == 30);
    CHECK(near(c.kd[0], 1.2f) && c.kd[2] == 1 && c.kd[10] == 4 && c.kd[13] == 4 && c.kd[14] == 2 && c.kd[21] == 2);
    CHECK(near(c.q[13], 1.4f, 1e-5f));    // 무릎: 56 / 40
    CHECK(near(c.q[0], 0.7f, 1e-5f));     // 머리: 7 / 10
    CHECK(near(c.q[2], 0.7f, 1e-5f));     // 팔: 14 / 20
    CHECK(near(c.q[10], 1.0f, 1e-5f));    // 고관절 pitch: 40 / 40
    CHECK(near(c.q[12], 0.9f, 1e-5f));    // 고관절 yaw: 36 / 40
    CHECK(near(c.q[14], 1.2f, 1e-5f)); }  // 발목: 36 / 30
  // 출력은 ±3으로 자른다. 목표는 관절 범위로 자르지 않는다
  { Fake f; f.out.fill(100.f); GetUp g = make(f); g.start(); CHECK(g.step(standing()));
    JointArray m = kOffset; m[13] = kOffset[13] + 3.f;            // 측정각을 목표(기준 + 3)에 맞추면 자르지 않은 목표가 그대로 나온다
    CHECK(near(g.command(m).q[13], 3.4f, 1e-5f));                 // 무릎의 범위(2.23)를 넘지만 자르지 않는다
    CHECK(g.step(standing())); CHECK(near(f.seen[50 + 13], 3.f)); }   // 다음 입력의 "앞 출력"도 자른 값이다

  // 3. 첫 step 전에는 측정각을 그대로 보낸다 (힘 0, 감쇠만)
  { Fake f; GetUp g = make(f); g.start(); JointArray m; for (int i = 0; i < 22; ++i) m[i] = 0.1f * i - 1.f;
    const JointCommand c = g.command(m); for (int i = 0; i < 22; ++i) CHECK(c.q[i] == m[i]);
    CHECK(c.kp[13] == 40 && !g.done() && !g.failed() && f.calls == 0); }

  // 4. 다 일어남: 똑바로 서 있고 다리가 기준 자세인 것이 0.4초(20번) 이어져야 한다. 각속도는 보지 않는다
  { Fake f; GetUp g = make(f); g.start();
    for (int i = 0; i < 19; ++i) { CHECK(g.step(standing())); CHECK(!g.done()); }
    CHECK(g.step(standing())); CHECK(g.done() && !g.failed()); }
  { Fake f; GetUp g = make(f); g.start(); GetUpInputs in = standing(); in.pitch = 9 * D;        // 기울기 9°
    for (int i = 0; i < 40; ++i) g.step(in); CHECK(!g.done());
    in.pitch = 0; in.roll = -9 * D; for (int i = 0; i < 40; ++i) g.step(in); CHECK(!g.done());
    in.roll = 6 * D; in.pitch = 6 * D; for (int i = 0; i < 40; ++i) g.step(in); CHECK(!g.done()); }   // 둘을 합친 기울기는 8°를 넘는다
  // 로봇에서 본 것(2026-12-29): 일어섰지만(기울기 1°, 다리 6°) 몸이 계속 움직였다(각속도 133°/s). "멈춤"을 기다리다 3초가 지나
  // 실패가 되어, 서 있는 로봇의 힘이 빠졌다. 그래서 몸이 움직여도 서 있는 자세가 이어지면 다 일어난 것으로 본다(B-Human도 멈춤을 보지 않는다)
  { Fake f; GetUp g = make(f); g.start(); GetUpInputs moving = standing(); moving.gyro = {0, 2.3f, 0};
    for (int i = 0; i < 90; ++i) g.step(lying());
    for (int i = 0; i < 19; ++i) { g.step(moving); CHECK(!g.done() && !g.failed()); }
    g.step(moving); CHECK(g.done() && !g.failed()); }
  { Fake f; GetUp g = make(f); g.start(); GetUpInputs in = standing(); in.q[19] += 0.5f;         // 오른쪽 무릎이 0.5 rad 벗어남
    for (int i = 0; i < 40; ++i) g.step(in); CHECK(!g.done());
    in = standing(); in.q[3] += 1.f; in.q[0] = 0.8f; for (int i = 0; i < 20; ++i) g.step(in); CHECK(g.done()); }   // 팔과 머리는 보지 않는다
  { Fake f; GetUp g = make(f); g.start();                                                        // 중간에 한 번 벗어나면 다시 센다
    for (int i = 0; i < 15; ++i) g.step(standing());
    GetUpInputs leaning = standing(); leaning.pitch = 9 * D; g.step(leaning);
    for (int i = 0; i < 19; ++i) { g.step(standing()); CHECK(!g.done()); }
    g.step(standing()); CHECK(g.done()); }

  // 5. 실패: 3초(150번) 안에 다 일어나지 못함
  { Fake f; GetUp g = make(f); g.start();
    for (int i = 0; i < 149; ++i) { CHECK(g.step(lying())); CHECK(!g.failed()); }
    g.step(lying()); CHECK(g.failed() && !g.done()); }
  { Fake f; GetUp g = make(f); g.start();                                    // 시간 안에 다 일어났으면 그 뒤에도 실패가 아니다
    for (int i = 0; i < 100; ++i) g.step(lying());
    for (int i = 0; i < 20; ++i) g.step(standing()); CHECK(g.done());
    for (int i = 0; i < 100; ++i) g.step(standing()); CHECK(g.done() && !g.failed()); }

  { Fake f; GetUp g = make(f); g.start(); GetUpInputs crouch = standing(); crouch.q[13] += 0.5f;
    for (int i = 0; i < 150; ++i) g.step(crouch); CHECK(g.failed() && !g.done()); }      // 다리가 기준 자세가 아니면(주저앉음) 실패
  { Fake f; GetUp g = make(f); g.start();
    for (int i = 0; i < 131; ++i) g.step(lying());
    for (int i = 0; i < 19; ++i) g.step(standing()); CHECK(g.failed() && !g.done()); }   // 3초가 됐을 때 서 있은 지 0.38초뿐이면 실패

  // 6. 모델이 실패하거나 숫자가 아닌 값을 내면 step이 false이고 실패이다
  { Fake f; f.ok = false; GetUp g = make(f); g.start(); CHECK(!g.step(standing())); CHECK(g.failed()); }
  { Fake f; f.out[7] = NAN; GetUp g = make(f); g.start(); CHECK(!g.step(standing())); CHECK(g.failed());
    const JointCommand c = g.command(kOffset); for (int i = 0; i < 22; ++i) CHECK(std::isfinite(c.q[i])); }   // 보내는 값은 숫자이다
  { Fake f; f.out[3] = INFINITY; GetUp g = make(f); g.start(); CHECK(!g.step(standing())); }
  { Fake f; GetUp g = make(f); g.start(); GetUpInputs in = standing(); in.q[4] = NAN; CHECK(!g.step(in)); CHECK(g.failed() && f.calls == 0); }   // 입력이 숫자가 아니면 모델을 돌리지 않는다

  // 7. start()를 다시 부르면 처음으로 돌아간다
  { Fake f; f.out.fill(1.f); GetUp g = make(f); g.start();
    for (int i = 0; i < 150; ++i) g.step(lying()); CHECK(g.failed());
    g.start(); CHECK(!g.failed() && !g.done());
    JointArray m{}; CHECK(g.command(m).q[13] == 0);                      // 앞 시도의 목표는 잊는다
    f.out.fill(0.f); CHECK(g.step(standing())); for (int i = 50; i < 72; ++i) CHECK(f.seen[i] == 0);   // 첫 입력의 "앞 출력"은 0
    for (int i = 0; i < 19; ++i) g.step(standing()); CHECK(g.done()); }   // 시계도 처음부터 (150번이 넘었지만 실패가 아니다)

  // 8. GetUpSettings를 따른다
  { Fake f; GetUpSettings s; s.timeout_s = 1.0; GetUp g = make(f, s); g.start();
    for (int i = 0; i < 49; ++i) { g.step(lying()); CHECK(!g.failed()); }
    g.step(lying()); CHECK(g.failed()); }
  { Fake f; GetUpSettings s; s.done_hold_s = 0.2; GetUp g = make(f, s); g.start();
    for (int i = 0; i < 9; ++i) { g.step(standing()); CHECK(!g.done()); }
    g.step(standing()); CHECK(g.done()); }
  { Fake f; GetUpSettings s; s.done_tilt_rad = 15 * D; s.done_leg_rad = 0.6f; GetUp g = make(f, s); g.start();
    GetUpInputs in = standing(); in.pitch = 9 * D; in.gyro = {0.5f, 0.5f, 0}; in.q[19] += 0.5f;
    for (int i = 0; i < 20; ++i) g.step(in); CHECK(g.done()); }

  // 검토 I6: 마지막 step에서 본 값을 알려 준다. 실패했을 때 무엇이 모자랐는지 로그에 남기는 데 쓴다
  { Fake f; GetUp g = make(f); g.start(); GetUpInputs in = standing(); in.pitch = 9 * D; in.gyro = {0.5f, 0.5f, 0}; in.q[19] += 0.5f; in.q[3] += 1.f;
    CHECK(g.step(in)); CHECK(near(g.lastTilt(), 9 * D) && near(g.lastGyro(), 0.70711f) && near(g.lastLegError(), 0.5f));
    in = standing(); in.roll = -30 * D; CHECK(g.step(in)); CHECK(near(g.lastTilt(), 30 * D) && g.lastGyro() == 0 && near(g.lastLegError(), 0)); }

  // 9. 일어나는 동안의 기록: 0.2초(10번)마다 한 줄. 그때의 기울기와 다리, 그 사이 각속도 크기의 가장 작은 값과 큰 값, 가장 클 때의 세 축 값.
  //    로봇에서 일어선 뒤 몸이 왜 멈추지 않는지(어느 축이, 얼마나, 계속인지) 보려는 것이다
  { Fake f; GetUp g = make(f); g.start(); CHECK(g.traceCount() == 0);
    GetUpInputs in = lying();
    for (int i = 0; i < 10; ++i) { in.gyro = {0, 0.1f * (i + 1), 0}; if (i == 4) in.gyro = {0.3f, -2.f, 0.1f}; g.step(in); if (i < 9) CHECK(g.traceCount() == 0); }
    CHECK(g.traceCount() == 1);
    const GetUpTraceRow r = g.trace(0);
    CHECK(near(r.tilt, 90 * D) && near(r.leg, 0) && near(r.gyro_min, 0.1f) && near(r.gyro_max, std::sqrt(0.09f + 4.f + 0.01f)));
    CHECK(near(r.gyro_at_max[0], 0.3f) && near(r.gyro_at_max[1], -2.f) && near(r.gyro_at_max[2], 0.1f));
    for (int i = 0; i < 9; ++i) g.step(standing());
    CHECK(g.traceCount() == 1);                                                              // 아직 0.2초가 안 됐다
    g.step(standing()); CHECK(g.traceCount() == 2 && g.trace(1).tilt == 0 && g.trace(1).gyro_max == 0 && g.trace(1).gyro_min == 0);   // 구간마다 새로 센다
    for (int i = 0; i < 400; ++i) g.step(lying());
    CHECK(g.traceCount() == kGetUpTraceMax);                                                 // 가득 차면 더 적지 않는다
    g.start(); CHECK(g.traceCount() == 0); }

  std::puts("ok");
  return 0;
}
