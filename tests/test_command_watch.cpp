#include "guard/command_watch.h"
#include "check.h"
using V = CommandWatch::Verdict;
int main() {
  { CommandWatch w; CHECK(w.check(0) == V::kNoLimpCommand); }
  { CommandWatch w; w.onCommand(true, 1.0); CHECK(w.check(1.05) == V::kSafe); CHECK(w.check(1.2) == V::kNoLimpCommand); }
  { CommandWatch w; w.onCommand(false, 1.0); w.onCommand(true, 1.001);  // 다른 프로그램의 명령이 우리 명령 사이에 섞임
    CHECK(w.check(1.002) == V::kStiffCommand); w.onCommand(true, 1.6); CHECK(w.check(1.61) == V::kSafe); }
}
