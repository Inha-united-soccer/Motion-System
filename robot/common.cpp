#include "robot/common.h"

#include <pthread.h>
#include <sched.h>
#include <unistd.h>

#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <exception>
#include <fstream>

double now() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

void logLine(const char* format, ...) {
  char text[512];
  va_list args;
  va_start(args, format);
  std::vsnprintf(text, sizeof text, format, args);
  va_end(args);

  timespec t;
  clock_gettime(CLOCK_REALTIME, &t);
  tm local;
  localtime_r(&t.tv_sec, &local);
  std::printf("%02d:%02d:%02d.%03ld %s\n", local.tm_hour, local.tm_min, local.tm_sec, t.tv_nsec / 1000000, text);
  std::fflush(stdout);
}

Config loadConfig() {
  std::ifstream file("config/motion.cfg");
  std::string error = "config/motion.cfg를 열 수 없습니다. motion_system 폴더에서 실행하세요.";
  if (file) {
    if (auto config = parseConfig(file, &error)) return *config;
    error = "config/motion.cfg의 " + error;
  }
  logLine("%s", error.c_str());
  std::exit(1);
}

void useCores(const std::vector<int>& cores) {
  cpu_set_t set;
  CPU_ZERO(&set);
  for (int core : cores) CPU_SET(core, &set);
  if (const int error = pthread_setaffinity_np(pthread_self(), sizeof set, &set)) {
    logLine("주의: %d번 코어를 쓰도록 정하지 못했습니다 (%s)", cores.front(), std::strerror(error));
  }
}

std::optional<RobotMode> readMode(B1LocoClient& client) {
  booster::robot::b1::GetModeResponse response;
  try {
    if (client.GetMode(response) != 0) return std::nullopt;
  } catch (const std::exception& error) {  // 응답 내용이 깨져 있으면 SDK가 예외를 던진다
    logLine("주의: 로봇 모드 응답이 잘못됐습니다 (%s)", error.what());
    return std::nullopt;
  }
  return static_cast<RobotMode>(response.mode_);
}

bool changeToDamping(B1LocoClient& client) {
  const double deadline = now() + 3.0;
  do {
    client.ChangeMode(booster::robot::RobotMode::kDamping);
    usleep(50000);
    if (readMode(client) == RobotMode::kDamping) return true;
  } while (now() < deadline);
  logLine("주의: DAMP로 바꾸지 못했습니다. 리모컨 LT+BACK을 누르세요.");
  return false;
}

const char* modeName(RobotMode mode) {
  switch (mode) {
    case RobotMode::kDamping: return "DAMP";
    case RobotMode::kPrepare: return "PREP";
    case RobotMode::kWalking: return "WALK";
    case RobotMode::kCustom: return "CUSTOM";
    case RobotMode::kSoccer: return "SOCCER";
    default: return "알 수 없음";
  }
}
