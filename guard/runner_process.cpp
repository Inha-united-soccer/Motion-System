#include "guard/runner_process.h"

#include <fcntl.h>
#include <sys/prctl.h>
#include <sys/wait.h>
#include <unistd.h>

#include <csignal>

#include "common/log.h"

RunnerProcess::RunnerProcess(const std::string& path) {
  int fds[2];
  if (pipe(fds) != 0) return;
  fcntl(fds[0], F_SETFD, FD_CLOEXEC);
  fcntl(fds[1], F_SETFD, FD_CLOEXEC);
  const pid_t guard = getpid();
  pid_ = fork();
  if (pid_ == 0) {
    prctl(PR_SET_PDEATHSIG, SIGTERM);  // 감시 프로그램이 죽으면 모션 프로그램도 끝낸다
    close(fds[1]);
    char go;
    // 감시 프로그램이 한 글자를 쓰면 시작하고, 쓰지 않고 닫으면(죽으면) 그냥 끝난다.
    if (getppid() != guard || read(fds[0], &go, 1) != 1) _exit(1);
    execl(path.c_str(), path.c_str(), static_cast<char*>(nullptr));
    _exit(127);
  }
  close(fds[0]);
  start_fd_ = fds[1];
  started_ = pid_ > 0;
}

void RunnerProcess::release() {
  if (write(start_fd_, "1", 1) != 1) logLine("모션 프로그램에 시작 신호를 보내지 못했습니다.");
  close(start_fd_);
  start_fd_ = -1;
}

bool RunnerProcess::exited() {
  if (pid_ > 0 && waitpid(pid_, nullptr, WNOHANG) == pid_) pid_ = -1;
  return pid_ < 0;
}

void RunnerProcess::stop() {
  if (!exited()) kill(pid_, SIGTERM);
  for (const double deadline = now() + 4.0; !exited() && now() < deadline;) usleep(20000);
  if (!exited()) {
    kill(pid_, SIGKILL);
    waitpid(pid_, nullptr, 0);
    pid_ = -1;
  }
}
