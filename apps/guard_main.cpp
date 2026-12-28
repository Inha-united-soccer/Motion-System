// motion_guard: 감시 프로그램. 로봇에서 켜는 것은 이 프로그램이고, 모션 프로그램(motion_runner)은 이 프로그램이 켠다.
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <csignal>
#include <cstring>
#include <string>

#include "common/config.h"
#include "common/cpu.h"
#include "common/log.h"
#include "guard/guard.h"
#include "guard/runner_process.h"
#include "robot/connect.h"

namespace {
std::atomic<bool> g_stop{false};
}

int main(int, char** argv) {
  // 두 번 실행되는 것을 막는다.
  const int lock = open("/tmp/motion_system.lock", O_CREAT | O_RDWR | O_CLOEXEC, 0666);
  if (lock < 0 || flock(lock, LOCK_EX | LOCK_NB) != 0) {
    logLine("이미 실행 중입니다. (%s)", std::strerror(errno));
    return 1;
  }
  // motion.cfg 파일 읽기
  const Config config = loadConfig();

  std::signal(SIGPIPE, SIG_IGN);  // ssh가 끊겨 출력이 실패해도 DAMP로 바꾸기 전에 죽지 않는다
  // Ctrl+Z로 멈춰 있으면 F1도 듣지 못한다. 자식도 이 설정을 물려받는다.
  for (int signal : {SIGTSTP, SIGTTIN, SIGTTOU}) std::signal(signal, SIG_IGN);

  // 통신 스레드가 생기기 전에 모션 프로그램을 자식으로 만들어 둔다.
  const std::string self = argv[0];
  RunnerProcess runner(self.substr(0, self.rfind('/') + 1) + "motion_runner");
  if (!runner.started()) {
    logLine("모션 프로그램을 켤 수 없습니다. (%s)", std::strerror(errno));
    return 1;
  }
  for (int signal : {SIGINT, SIGTERM, SIGHUP}) std::signal(signal, [](int) { g_stop = true; });

  useCores(kOtherCores); // 감시 프로그램 0~3번 코어 / 모션 프로그램 4~5번 코어
  connectRobot(config.network);
  
  Guard guard(config, &runner);
  runner.release();
  _exit(guard.run(g_stop));  // SDK 정리 과정에서 멈추지 않도록 바로 끝낸다
}
