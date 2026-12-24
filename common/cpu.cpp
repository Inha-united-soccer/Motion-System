#include "common/cpu.h"

#include <pthread.h>
#include <sched.h>

#include <cstring>

#include "common/log.h"

void useCores(const std::vector<int>& cores) {
  cpu_set_t set;
  CPU_ZERO(&set);
  for (int core : cores) CPU_SET(core, &set);
  if (const int error = pthread_setaffinity_np(pthread_self(), sizeof set, &set)) {
    logLine("주의: %d번 코어를 쓰도록 정하지 못했습니다 (%s)", cores.front(), std::strerror(error));
  }
}

void useRealtimePriority(int priority) {
  sched_param param{};
  param.sched_priority = priority;
  if (const int error = pthread_setschedparam(pthread_self(), SCHED_FIFO, &param)) {
    logLine("주의: 우선순위를 높이지 못했습니다 (%s). 그대로 계속합니다.", std::strerror(error));
  }
}
