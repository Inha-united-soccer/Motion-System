#pragma once
#include <memory>
#include <string>

// ONNX 파일 하나를 읽어 실행한다. ONNX Runtime은 이 파일에서만 쓴다.
// 정책(motion/policy)에는 run()을 함수로 넘겨준다.
class OnnxModel {
 public:
  // 파일을 읽는다. 아래 가운데 하나라도 아니면 error에 이유를 쓰고 nullptr를 돌려준다.
  //   - 입력이 (1, inputs), 출력이 (1, outputs)인 float32가 하나씩이다
  //   - 0을 넣었을 때 숫자가 나온다
  static std::unique_ptr<OnnxModel> load(const std::string& path, int inputs, int outputs, std::string* error);
  ~OnnxModel();

  // input에서 inputs개를 읽어 output에 outputs개를 쓴다. 실패하면 false.
  // 한 스레드에서만 부른다. 계산은 부른 스레드 안에서 하고, 스레드를 따로 만들지 않는다.
  bool run(const float* input, float* output);

 private:
  struct Impl;
  explicit OnnxModel(std::unique_ptr<Impl> impl);
  std::unique_ptr<Impl> impl_;
};
