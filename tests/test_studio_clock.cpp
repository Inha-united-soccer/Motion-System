#include <algorithm>
#include <array>

#include "ros/clock_stamp.h"
#include "check.h"

int main() {
  int64_t now = 0;
  constexpr int64_t epoch = 1'798'556'713'913'900'040;
  int samples = 0;
  int64_t previous = -1, max_gap = 0;
  for (int64_t t : std::array<int64_t, 5>{0, 0, epoch, epoch, epoch + 2'000'000}) {
    if (!clockStamp(t, now)) continue;
    ++samples;
    if (previous >= 0) max_gap = std::max(max_gap, now - previous);
    previous = now;
  }
  CHECK(samples == 3 && max_gap == 2'000'000);
  for (int64_t earlier : {epoch, int64_t{0}}) {
    bool failed = false;
    try {
      clockStamp(earlier, now);
    } catch (const std::runtime_error&) {
      failed = true;
    }
    CHECK(failed && now == epoch + 2'000'000);
  }
}
