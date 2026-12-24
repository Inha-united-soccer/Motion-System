#include "common/log.h"

#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <ctime>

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
