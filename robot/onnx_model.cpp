#include "robot/onnx_model.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <utility>
#include <vector>

#include <onnxruntime_cxx_api.h>
#include <onnxruntime_session_options_config_keys.h>

struct OnnxModel::Impl {
  Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "motion_system"};
  Ort::Session session{nullptr};
  std::string input_name, output_name;
  std::vector<float> input, output;  // ONNX Runtime이 직접 읽고 쓰는 자리
  Ort::Value input_value{nullptr}, output_value{nullptr};
};

namespace {

// 입력이나 출력 하나가 (1, size)인 float32인지 본다. 첫 칸이 정해지지 않은 파일(-1)도 받는다.
bool hasShape(const Ort::TypeInfo& info, int size) {
  if (info.GetONNXType() != ONNX_TYPE_TENSOR) return false;
  const auto tensor = info.GetTensorTypeAndShapeInfo();
  const std::vector<int64_t> shape = tensor.GetShape();
  return tensor.GetElementType() == ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT && shape.size() == 2 &&
         (shape[0] == 1 || shape[0] == -1) && shape[1] == size;
}

}  // namespace

OnnxModel::OnnxModel(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
OnnxModel::~OnnxModel() = default;

std::unique_ptr<OnnxModel> OnnxModel::load(const std::string& path, int inputs, int outputs, std::string* error) {
  try {
    auto impl = std::make_unique<Impl>();

    // 계산을 부른 스레드 안에서만 하게 한다. ONNX Runtime이 스레드를 따로 만들면 제어 스레드의 코어(4번)에 몰려
    // 정책이 50 Hz를 못 맞출 수 있다.
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    options.SetInterOpNumThreads(1);
    options.SetExecutionMode(ExecutionMode::ORT_SEQUENTIAL);
    options.AddConfigEntry(kOrtSessionOptionsConfigAllowIntraOpSpinning, "0");
    options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    impl->session = Ort::Session(impl->env, path.c_str(), options);

    if (impl->session.GetInputCount() != 1 || impl->session.GetOutputCount() != 1 ||
        !hasShape(impl->session.GetInputTypeInfo(0), inputs) || !hasShape(impl->session.GetOutputTypeInfo(0), outputs)) {
      *error = "입력이 (1, " + std::to_string(inputs) + "), 출력이 (1, " + std::to_string(outputs) +
               ")인 float32 하나씩이어야 합니다: " + path;
      return nullptr;
    }

    // 입력과 출력의 이름은 파일에서 읽는다.
    Ort::AllocatorWithDefaultOptions allocator;
    impl->input_name = impl->session.GetInputNameAllocated(0, allocator).get();
    impl->output_name = impl->session.GetOutputNameAllocated(0, allocator).get();

    // 우리 배열을 감싼 텐서를 한 번만 만들어 두고 계속 쓴다. run()에서 메모리를 새로 잡지 않기 위해서이다.
    impl->input.assign(static_cast<std::size_t>(inputs), 0.f);
    impl->output.assign(static_cast<std::size_t>(outputs), 0.f);
    const Ort::MemoryInfo memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    const std::array<int64_t, 2> input_shape{1, inputs}, output_shape{1, outputs};
    impl->input_value = Ort::Value::CreateTensor<float>(memory, impl->input.data(), impl->input.size(),
                                                        input_shape.data(), input_shape.size());
    impl->output_value = Ort::Value::CreateTensor<float>(memory, impl->output.data(), impl->output.size(),
                                                         output_shape.data(), output_shape.size());

    // 0을 넣어 한 번 돌려 본다.
    std::unique_ptr<OnnxModel> model(new OnnxModel(std::move(impl)));
    std::vector<float> zeros(static_cast<std::size_t>(inputs), 0.f), result(static_cast<std::size_t>(outputs));
    if (!model->run(zeros.data(), result.data()) ||
        !std::all_of(result.begin(), result.end(), [](float v) { return std::isfinite(v); })) {
      *error = "0을 넣었을 때 숫자가 나오지 않습니다: " + path;
      return nullptr;
    }
    return model;
  } catch (const std::exception& e) {  // Ort::Exception도 여기서 잡힌다
    *error = std::string("ONNX 파일을 읽지 못했습니다 (") + e.what() + "): " + path;
    return nullptr;
  }
}

bool OnnxModel::run(const float* input, float* output) {
  try {
    std::copy(input, input + impl_->input.size(), impl_->input.begin());
    const char* const input_names[] = {impl_->input_name.c_str()};
    const char* const output_names[] = {impl_->output_name.c_str()};
    impl_->session.Run(Ort::RunOptions{nullptr}, input_names, &impl_->input_value, 1, output_names,
                       &impl_->output_value, 1);
    std::copy(impl_->output.begin(), impl_->output.end(), output);
    return true;
  } catch (const std::exception&) {  // Ort::Exception도 여기서 잡힌다
    return false;
  }
}
