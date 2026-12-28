#include <algorithm>
#include <cmath>
#include "motion/policy.h"
#include "check.h"
static bool near(float a, float b, float tol = 1e-4f) { return std::fabs(a - b) < tol; }
// 가짜 모델: 받은 입력을 적어 두고, 정해 둔 출력을 낸다.
struct Fake { std::array<float, 516> seen{}; std::array<float, 21> out{}; int calls = 0; bool ok = true; };
static Policy make(Fake& f) {
  return Policy([&f](const float* in, float* out) {
    std::copy(in, in + 516, f.seen.begin()); std::copy(f.out.begin(), f.out.end(), out); ++f.calls; return f.ok; });
}
static PolicyInputs still() { PolicyInputs in; in.q = Policy::startPose().q; return in; }   // 기본 자세로 똑바로 서 있다
static PolicyInputs go(float x, float y, float theta) { PolicyInputs in = still(); in.command.x = x; in.command.y = y; in.command.theta = theta; return in; }
static PolicyInputs kick(float ball_x, float ball_y, float theta = 0) {
  PolicyInputs in = still(); in.command.kick = true; in.command.kick_theta = theta; in.ball_x = ball_x; in.ball_y = ball_y; in.ball_age_s = 0; return in;
}
// 입력 516개에서 각 묶음이 시작하는 자리
enum { GAIT = 0, GRAVITY = 3, GYRO = 33, JOINT = 63, VEL = 263, ACTION = 283, GOAL = 483, KICK = 486, BALL = 496 };
int main() {
  // 기본 자세와 kp, kd
  { const JointCommand p = Policy::startPose();
    CHECK(p.q[0] == 0 && near(p.q[3], -1.4f) && near(p.q[9], 0.4f) && near(p.q[10], -0.2f) && near(p.q[13], 0.4f) && near(p.q[20], -0.2f));
    CHECK(p.kp[0] == 4 && p.kp[2] == 10 && p.kp[10] == 80 && p.kp[14] == 50 && p.kd[0] == 1 && p.kd[10] == 4 && p.kd[14] == 2); }
  // 입력의 순서. 첫 프레임이 10칸을 모두 채운다
  { Fake f; Policy p = make(f); p.start(); PolicyInputs in = still(); in.gyro = {0.1f, 0.2f, 0.3f}; in.dq[2] = 0.5f; in.q[2] += 0.25f;
    CHECK(p.step(in) && f.calls == 1 && p.arrived());
    CHECK(f.seen[GAIT] == 0 && near(f.seen[GAIT + 1], 1) && near(f.seen[GAIT + 2], 0));          // 서 있으면 박자 0, 위상 0
    for (int k = 0; k < 10; ++k) CHECK(near(f.seen[GRAVITY + 3 * k + 2], -1) && near(f.seen[GYRO + 3 * k + 1], 0.2f) && near(f.seen[JOINT + 20 * k], 0.25f));
    CHECK(near(f.seen[VEL], 0.5f));                                                              // 관절 속도는 지금 값만
    for (int i = ACTION; i < 516; ++i) CHECK(f.seen[i] == 0); }
  // 중력 방향: 앞으로 0.1, 오른쪽으로 0.2 rad 기울었다
  { Fake f; Policy p = make(f); p.start(); PolicyInputs in = still(); in.pitch = 0.1f; in.roll = -0.2f; p.step(in);
    CHECK(near(f.seen[GRAVITY + 27], 0.09983f) && near(f.seen[GRAVITY + 28], 0.19768f) && near(f.seen[GRAVITY + 29], -0.97517f)); }
  // 기억: 새 프레임이 맨 뒤
  { Fake f; Policy p = make(f); p.start(); PolicyInputs in = still(); in.gyro[2] = 0.3f; p.step(in); in.gyro[2] = 0.9f; p.step(in);
    CHECK(near(f.seen[GYRO + 26], 0.3f) && near(f.seen[GYRO + 29], 0.9f)); }
  // 출력 → 관절 목표, 직전 출력
  { Fake f; f.out[0] = 0.5f; f.out[1] = 3; f.out[10] = 2; f.out[20] = 1; Policy p = make(f); p.start();
    auto c = p.step(still()); const JointCommand base = Policy::startPose();
    CHECK(c && near(c->q[2], base.q[2] + 0.5f) && near(c->q[3], base.q[3] + 2));                 // 출력은 ±2로 자른다
    CHECK(near(c->q[12], 0.9f));                                                                 // Left_Hip_Yaw: 범위 ±1.0의 90%
    CHECK(c->kp == base.kp && c->kd == base.kd);
    p.step(still()); CHECK(near(f.seen[ACTION + 180], 0.5f) && near(f.seen[ACTION + 181], 2) && f.seen[ACTION + 160] == 0); }
  // 걸음 박자: 정책의 21번째 출력으로 1.0~2.0 Hz
  { Fake f; f.out[20] = 1; Policy p = make(f); p.start(); p.step(go(1, 0, 0));
    CHECK(!p.arrived() && near(f.seen[GAIT], 1.5f) && near(f.seen[GAIT + 1], 0.982287f) && near(f.seen[GAIT + 2], 0.187381f));   // 위상 0.03
    p.step(go(1, 0, 0)); CHECK(near(f.seen[GAIT], 2.0f) && near(f.seen[GAIT + 1], 0.904827f) && near(f.seen[GAIT + 2], 0.425779f)); }  // 위상 0.07
  // 목표: 0 0 0에서 다른 값이 되면 바로 따르고, 그 뒤 조금 바뀌면 부드럽게 따른다
  { Fake f; Policy p = make(f); p.start(); p.step(still()); p.step(go(0.3f, 0, 0));
    CHECK(near(f.seen[GOAL], 0.3f) && near(f.seen[GAIT], 1.5f));
    p.step(go(0.4f, 0, 0)); CHECK(near(f.seen[GOAL], 0.309091f)); }                              // 0.3 + 0.1 × 0.02 / 0.22
  { Fake f; Policy p = make(f); p.start(); p.step(still()); p.step(go(5, 0, 0)); CHECK(near(f.seen[GOAL], 3)); }                 // 3 m까지
  // 먼 목표도 받는다: 방향은 그대로, 정책에는 3 m로 들어간다
  { Fake f; Policy p = make(f); p.start(); p.step(still()); p.step(go(12, 0, 0)); CHECK(near(f.seen[GOAL], 3) && !p.arrived()); }
  { Fake f; Policy p = make(f); p.start(); p.step(still()); CHECK(p.step(go(-600, 800, 40)));
    CHECK(near(f.seen[GOAL], -1.8f, 1e-3f) && near(f.seen[GOAL + 1], 2.4f, 1e-3f) && std::isfinite(f.seen[GOAL + 2])); }
  // 킥 신호가 켜져 있는데 공이 없으면 차지 않고 제자리에 선다 (토픽의 킥은 x, y, theta가 0으로 들어온다)
  { Fake f; Policy p = make(f); p.start(); PolicyInputs in = kick(0.8f, 0, 1.0f); in.ball_age_s = 1e9; CHECK(p.step(in));
    CHECK(!p.kicking() && p.arrived() && f.seen[GOAL] == 0 && f.seen[GOAL + 1] == 0 && f.seen[GOAL + 2] == 0 && f.seen[KICK + 9] == 0); }
  // 각도는 아무리 커도 숫자가 아닌 값을 만들지 않는다 (걷기의 theta, 킥의 찰 방향)
  { Fake f; Policy p = make(f); p.start(); p.step(still()); CHECK(p.step(go(1, 0, 3e38f)));
    for (int i = GOAL; i < GOAL + 3; ++i) CHECK(std::isfinite(f.seen[i]) && std::fabs(f.seen[i]) < 4);
    CHECK(p.step(kick(0.8f, 0, -3e38f))); for (int i = GOAL; i < GOAL + 3; ++i) CHECK(std::isfinite(f.seen[i]) && std::fabs(f.seen[i]) < 4); }
  { Fake f; Policy p = make(f); p.start(); p.step(still()); p.step(go(0, 0, 0.5f)); CHECK(near(f.seen[GOAL + 2], 0.5f) && near(f.seen[GAIT], 1.5f)); }
  { Fake f; Policy p = make(f); p.start(); p.step(still()); p.step(go(0.04f, 0, 0.1f));
    CHECK(p.arrived() && f.seen[GOAL] == 0 && f.seen[GOAL + 2] == 0 && f.seen[GAIT] == 0); }     // 5 cm, 0.12 rad 안이면 도착
  { Fake f; Policy p = make(f); p.start(); PolicyInputs in = go(1, 0, 0); in.yaw = 1.5708f; p.step(in);
    CHECK(near(f.seen[GOAL], 1) && near(f.seen[GOAL + 1], 0)); }                                 // 몸이 어느 쪽을 보든 로봇 기준이다
  { Fake f; Policy p = make(f); p.start(); for (int i = 0; i < 50; ++i) p.step(go(1, 0, 0)); p.step(still());
    CHECK(p.arrived() && f.seen[GOAL] == 0 && f.seen[GAIT] == 0 && near(f.seen[GAIT + 1], 1)); } // 명령이 0 0 0이 되면 선다
  // 도착한 뒤에는 확실히 벗어났을 때만 다시 걷는다: 0.15 m를 0.3초 넘게
  { Fake f; Policy p = make(f); p.start(); p.step(still()); p.step(go(0.04f, 0, 0)); CHECK(p.arrived());
    for (int i = 0; i < 40; ++i) p.step(go(0.12f, 0, 0));
    CHECK(p.arrived());
    for (int i = 0; i < 60; ++i) p.step(go(0.4f, 0, 0));
    CHECK(!p.arrived() && near(f.seen[GOAL], 0.4f, 0.02f)); }
  // 킥
  { Fake f; Policy p = make(f); p.start(); p.step(still()); p.step(kick(0.8f, 0.1f));
    CHECK(p.kicking() && near(f.seen[GOAL], 0.3f) && near(f.seen[GOAL + 1], 0.1f) && near(f.seen[GOAL + 2], 0));                 // 공 뒤 0.5 m
    CHECK(f.seen[KICK + 8] == 0 && f.seen[KICK + 9] == 1 && near(f.seen[BALL + 18], 0.8f) && near(f.seen[BALL + 19], 0.1f) && f.seen[BALL + 16] == 0); }
  { Fake f; Policy p = make(f); p.start(); p.step(kick(0.8f, 0.1f, 1.5708f));
    CHECK(near(f.seen[GOAL], 0.8f, 1e-3f) && near(f.seen[GOAL + 1], -0.4f, 1e-3f) && near(f.seen[GOAL + 2], 1.5708f)); }
  { Fake f; Policy p = make(f); p.start(); PolicyInputs in = kick(0.8f, 0); in.ball_age_s = 1e9; p.step(in);
    CHECK(!p.kicking() && f.seen[KICK + 9] == 0 && f.seen[GOAL] == 0); }                         // 공이 안 보이면 시작하지 않는다
  { Fake f; Policy p = make(f); p.start(); p.step(still()); p.step(go(1, 0, 0)); PolicyInputs in = go(1, 0, 0); in.ball_x = 0.8f; in.ball_age_s = 0; p.step(in);
    CHECK(f.seen[BALL + 18] == 0 && f.seen[BALL + 19] == 0); }                                   // 킥 신호가 없으면 공은 0으로 넣는다
  { Fake f; Policy p = make(f); p.start(); p.step(kick(5, 0)); CHECK(near(f.seen[BALL + 18], 3) && near(f.seen[GOAL], 3)); }     // 공과 목표는 3 m까지
  // 조이스틱의 킥(kick_once): 공이 가까이 왔다가 멀어지면 끝낸다. 킥 신호가 꺼졌다 켜져야 다시 찬다
  { Fake f; Policy p = make(f); p.start(); PolicyInputs in = kick(0.5f, 0); in.command.kick_once = true; p.step(in); CHECK(p.kicking());
    in.ball_x = 1.3f; p.step(in); CHECK(!p.kicking() && p.arrived());
    in.ball_x = 0.8f; p.step(in); CHECK(!p.kicking());
    p.step(still()); p.step(in); CHECK(p.kicking()); }
  // 토픽의 킥: 찬 뒤에도 끝내지 않고 멀어진 공을 다시 쫓아간다
  { Fake f; Policy p = make(f); p.start(); p.step(kick(0.5f, 0)); p.step(kick(1.3f, 0));
    CHECK(p.kicking() && near(f.seen[GOAL], 0.8f) && f.seen[KICK + 9] == 1);
    p.step(still()); CHECK(!p.kicking() && p.arrived()); }                                       // 킥 신호가 꺼지면 끝낸다
  // 공 기억: 0.3초까지는 본 것, 그 뒤 0.5초는 몸이 돈 만큼 돌려서 쓰고, 더 지나면 킥을 끝낸다
  { Fake f; Policy p = make(f); p.start(); p.step(kick(1, 0));
    PolicyInputs in = kick(1, 0); in.ball_age_s = 0.4; in.yaw = 0.5f; p.step(in);
    CHECK(p.kicking() && near(f.seen[BALL + 18], 0.87758f) && near(f.seen[BALL + 19], -0.47943f));
    for (int i = 0; i < 26; ++i) p.step(in);
    CHECK(!p.kicking() && p.arrived());
    p.step(kick(1, 0)); CHECK(p.kicking()); }                                                    // 토픽: 공이 다시 보이면 바로 다시 시작한다
  { Fake f; Policy p = make(f); p.start(); PolicyInputs in = kick(1, 0); in.command.kick_once = true; p.step(in);
    in.ball_age_s = 1.0; for (int i = 0; i < 27; ++i) p.step(in); CHECK(!p.kicking());
    in.ball_age_s = 0; p.step(in); CHECK(!p.kicking()); }                                        // 조이스틱: 공을 놓쳐 끝났으면 다시 눌러야 한다
  // 모델이 실패하거나 숫자가 아닌 값을 냈다. 센서 값이 숫자가 아니어도 실패이다
  { Fake f; f.ok = false; Policy p = make(f); p.start(); CHECK(!p.step(still())); }
  { Fake f; f.out[3] = NAN; Policy p = make(f); p.start(); CHECK(!p.step(still())); }
  { Fake f; Policy p = make(f); p.start(); PolicyInputs in = still(); in.dq[5] = NAN; CHECK(!p.step(in) && f.calls == 0); }
  // 머리: BT가 준 각도 → 마지막으로 본 공 → 앞 1.5 m
  { Fake f; Policy p = make(f); p.start(); auto c = p.step(still()); CHECK(c->q[0] == 0 && near(c->q[1], 0.35145f, 1e-3f));
    PolicyInputs in = still(); in.ball_x = 1; in.ball_y = 1; in.ball_age_s = 0; c = p.step(in); CHECK(near(c->q[0], 0.785398f) && near(c->q[1], 0.37091f, 1e-3f));
    in.ball_age_s = 5; c = p.step(in); CHECK(near(c->q[0], 0.785398f));
    in.head_age_s = 0; in.head_pitch = 2; in.head_yaw = -3; c = p.step(in); CHECK(near(c->q[0], -1.0f) && near(c->q[1], 0.855f));
    in.head_age_s = 2.5; c = p.step(in); CHECK(near(c->q[0], 0.785398f)); }
  // start()는 기억을 지운다
  { Fake f; f.out[0] = 0.5f; Policy p = make(f); p.start(); p.step(go(1, 0, 0)); p.step(go(1, 0, 0)); p.start(); p.step(still());
    CHECK(f.seen[ACTION + 180] == 0 && f.seen[GAIT] == 0 && p.arrived() && !p.kicking()); }

  // 검토 M1: 조이스틱 킥이 "다시 눌러야 함"으로 끝난 뒤라도 토픽의 킥은 바로 듣는다
  { Fake f; Policy p = make(f); p.start(); PolicyInputs in = kick(0.5f, 0); in.command.kick_once = true; p.step(in);
    in.ball_x = 1.3f; p.step(in); CHECK(!p.kicking());
    in.command.kick_once = false; in.ball_x = 0.8f; p.step(in); CHECK(p.kicking()); }
  // 검토 M2: 찰 방향은 -π~π로 맞춰서 넣는다
  { Fake f; Policy p = make(f); p.start(); p.step(kick(0.8f, 0.1f, 4.71f));
    CHECK(near(f.seen[GOAL + 2], 4.71f - 6.283185f, 1e-3f) && near(f.seen[GOAL + 1], 0.6f, 1e-3f)); }
}
