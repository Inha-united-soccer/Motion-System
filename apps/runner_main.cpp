// motion_runner: 모션 프로그램. 관절 명령(힘 없음, 준비 자세, 정책), LED, 음성을 맡는다. motion_guard가 켠다.
#include <unistd.h>

#include <atomic>
#include <csignal>
#include <cstdio>

#include "common/config.h"
#include "common/cpu.h"
#include "motion/runner.h"
#include "robot/connect.h"

namespace {
std::atomic<bool> g_stop{false};
}

int main() {
  const Config config = loadConfig();
  const TopicNames topics = loadTopicNames();
  std::signal(SIGPIPE, SIG_IGN);  // ssh가 끊겨 출력이 실패해도 DAMP로 바꾸기 전에 죽지 않는다
  for (int signal : {SIGINT, SIGTERM, SIGHUP}) std::signal(signal, [](int) { g_stop = true; });

  useCores({kReceiveCore});  // 로봇 상태를 받는 스레드가 5번 코어를 쓰게 한다
  connectRobot(config.network);
  Runner runner(config, topics);
  runner.run(g_stop);
  std::fflush(stdout);
  _exit(0);  // SDK 정리 과정에서 멈추지 않도록 바로 끝낸다
}
