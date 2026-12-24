#pragma once
#include <sys/types.h>

#include <string>

// 모션 프로그램(자식 프로세스)을 켜고, 살아 있는지 보고, 끝낸다.
class RunnerProcess {
 public:
  // 자식을 만든다. 자식은 release()를 부를 때까지 실행을 미룬다.
  // 통신 스레드가 생기기 전(connectRobot 전)에 만들어야 한다.
  explicit RunnerProcess(const std::string& path);

  bool started() const { return started_; }  // 자식을 만드는 데 성공했는지
  void release();                            // 자식이 실행을 시작하게 한다. 한 번만 부른다
  bool exited();                             // 자식이 끝났으면 true
  void stop();                               // 끝내라고 알리고 4초 기다린다. 그래도 안 끝나면 강제로 끝낸다

 private:
  pid_t pid_ = -1;  // 끝났으면 -1
  int start_fd_ = -1;
  bool started_ = false;
};
