#pragma once
#include <memory>

#include "common/types.h"

// 몸체 LED의 색을 바꾼다. 두 함수 모두 응답 코드를 돌려주며 0이면 성공이다.
class Led {
 public:
  Led();
  ~Led();

  int setColor(Rgb color);
  int release();  // 색을 펌웨어에 돌려준다

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
