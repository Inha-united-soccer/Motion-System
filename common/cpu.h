#pragma once
#include <vector>

// 4번 코어는 관절 제어, 5번 코어는 로봇 상태 수신, 0~3번 코어는 나머지가 쓴다.
inline const std::vector<int> kOtherCores{0, 1, 2, 3};
constexpr int kControlCore = 4, kReceiveCore = 5;

// 이 스레드와, 이후 이 스레드가 만드는 스레드를 정해진 코어에서만 돌린다.
void useCores(const std::vector<int>& cores);

// 이 스레드를 다른 프로그램보다 먼저 돌게 한다(SCHED_FIFO). 권한이 없으면 경고만 하고 계속한다.
void useRealtimePriority(int priority);
