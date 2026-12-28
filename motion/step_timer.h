#pragma once

// 정해진 간격마다 한 번씩 "지금 할 차례"라고 알려 준다. 정책을 20 ms마다 한 번 돌리는 데 쓴다.
//   - 조금 늦게 물어봐도 시계는 정해진 눈금대로 간다. 그래서 평균 간격이 정확히 맞는다.
//   - 간격의 절반보다 많이 늦으면 그때부터 다시 센다. 밀린 것을 몰아서 돌리지 않는다.
//     몰아서 돌리면 정책의 시계(걸음 박자, 입력 기록)가 실제 시간보다 빨라진다.
class StepTimer {
 public:
  explicit StepTimer(double period) : period_(period) {}

  void start(double now) { next_ = now; }  // 지금부터 센다. 첫 차례는 바로이다

  // 할 차례이면 true를 주고 다음 차례를 잡는다.
  bool due(double now) {
    if (now < next_) return false;
    if (now - next_ > period_ / 2) next_ = now;
    next_ += period_;
    return true;
  }

 private:
  double period_;
  double next_ = 0;
};
