#include "robot/sound.h"

#include <spawn.h>
#include <sys/wait.h>

#include <csignal>
#include <cstring>

#include "common/log.h"

extern char** environ;

void Sound::play(const char* file) {
  stop();
  const char* const args[] = {"paplay", file, nullptr};
  if (const int error = posix_spawnp(&player_, "paplay", nullptr, nullptr, const_cast<char* const*>(args), environ)) {
    player_ = -1;
    logLine("주의: 소리를 낼 수 없습니다 (paplay: %s)", std::strerror(error));
  }
}

void Sound::stop() {
  if (player_ < 0) return;
  kill(player_, SIGTERM);
  waitpid(player_, nullptr, 0);
  player_ = -1;
}

void Sound::check() {
  int status = 0;
  if (player_ < 0 || waitpid(player_, &status, WNOHANG) != player_) return;
  player_ = -1;
  if (status != 0) logLine("주의: 소리를 내지 못했습니다. 스피커와 pulseaudio를 확인하세요.");
}
