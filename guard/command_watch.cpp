#include "guard/command_watch.h"

void CommandWatch::onCommand(bool limp, double now) { (limp ? last_limp_ : last_stiff_) = now; }

CommandWatch::Verdict CommandWatch::check(double now) const {
  if (now - last_stiff_ < 0.5) return Verdict::kStiffCommand;
  if (now - last_limp_ > 0.1) return Verdict::kNoLimpCommand;
  return Verdict::kSafe;
}
