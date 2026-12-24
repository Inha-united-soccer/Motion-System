#pragma once
#include "common/types.h"

// 힘 없음 명령: kp=0이라 자세를 잡지 않고, 감쇠만 걸어 손으로 움직이면 부드럽게 따라온다.
JointCommand limpCommand(const JointArray& measured);
