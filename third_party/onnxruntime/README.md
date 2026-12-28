# ONNX Runtime 헤더

`include/`는 ONNX Runtime 1.22.0의 C/C++ 헤더이다. https://github.com/microsoft/onnxruntime 의 `v1.22.0` 태그,
`include/onnxruntime/core/session/`에서 받았다. 라이선스는 `LICENSE`(MIT)에 있다.

라이브러리 파일(`libonnxruntime.so`)은 저장소에 넣지 않고 로봇에 있는 것을 쓴다. `CMakeLists.txt`가 아래 순서로 찾는다.

1. `third_party/onnxruntime/lib/` (직접 넣었을 때)
2. `/opt/booster/lib/motion/` (펌웨어가 쓰는 것)
3. `~/.local/lib/python3*/site-packages/onnxruntime/capi/` (pip로 깔린 것)

헤더(1.22)보다 새 라이브러리(예: 1.30)와도 같이 쓸 수 있다. ONNX Runtime은 예전 버전의 헤더로 만든 프로그램을 계속 받아 준다.
