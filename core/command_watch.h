#pragma once

// rt/joint_ctrl로 나오는 관절 명령을 지켜보고, 지금 CUSTOM에 들어가도 되는지 판단한다.
class CommandWatch {
 public:
  enum class Verdict {
    kSafe,
    kNoLimpCommand,  // 힘 없는 명령이 나오지 않는다. 펌웨어가 자기 준비 자세로 움직일 수 있다
    kStiffCommand,   // 힘이 들어간 명령이 나온다. 다른 프로그램이 관절을 움직이고 있다
  };

  void onCommand(bool limp, double now);  // limp: 모든 관절의 kp가 0
  Verdict check(double now) const;

 private:
  double last_limp_ = -1e9, last_stiff_ = -1e9;
};
