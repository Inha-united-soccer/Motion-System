#pragma once
#include <memory>
#include <optional>

#include "common/types.h"

const char* modeName(RobotMode mode);

// 로봇 모드를 읽고 바꾼다. 요청마다 응답을 기다리며, 응답이 없으면 1초쯤 걸린다.
class ModeClient {
 public:
  ModeClient();
  ~ModeClient();

  std::optional<RobotMode> read();  // 못 읽으면 nullopt
  int change(RobotMode mode);       // 응답 코드. 0이면 요청이 받아들여졌다
  bool changeToDamping();           // DAMP가 확인될 때까지 최대 3초 동안 요청한다. 확인되면 true

  // CUSTOM에 들어갈 때 펌웨어가 할 일을 정한다. 0: 펌웨어 준비 자세로 이동(기본값), 1: 힘 0.
  // 응답 코드를 돌려준다. 이 기능이 없는 펌웨어는 0이 아닌 값을 준다.
  int setCustomEntryPolicy(int policy);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
