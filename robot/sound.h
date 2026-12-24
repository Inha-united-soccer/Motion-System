#pragma once
#include <sys/types.h>

// 스피커로 WAV 파일을 재생한다(paplay). 한 스레드에서만 쓴다.
class Sound {
 public:
  ~Sound() { stop(); }

  void play(const char* file);  // 나오던 소리는 끊고 새로 재생한다. 바로 돌아온다
  void stop();                  // 나오던 소리를 끊는다
  void check();                 // 재생이 끝났는지 본다. 실패했으면 기록한다. 가끔 불러 준다

 private:
  pid_t player_ = -1;  // 재생 중인 paplay. 없으면 -1
};
