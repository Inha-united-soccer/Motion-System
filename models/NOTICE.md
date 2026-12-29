# models/ 안의 파일의 출처

| 파일 | 출처 | 라이선스 |
|---|---|---|
| `walk_kick.onnx` | 우리가 학습한 걷기·킥 정책(walk_kick_v3, `model_35100`)을 변환한 것 | - |
| `K1_fast_standup.onnx` | B-Human `MachineLearning` 저장소의 `IsaacGymRL/pre-trained/GetUp/Additional Policies/K1_fast_standup.onnx`를 그대로 가져온 것 | Apache License 2.0 (그 저장소의 `IsaacGymRL/LICENSE`) |

## K1_fast_standup.onnx

- B-Human(브레멘 대학교, DFKI)이 학습해 공개한 K1용 fast 일어나기 정책이다. 입력 72개, 출력 22개.
- 저장소: https://github.com/bhuman/MachineLearning
- 함께 쓰는 게인은 같은 폴더 `motorParameters_k1.cfg`의 `low`이다. 그 값은 `motion/getup.cpp`에 적혀 있다.
- 쓰는 방법(입력의 순서, 목표를 만드는 식)은 B-Human의 `GetUpEngine.cpp`를 따랐다. 코드는 복사하지 않았다.
- 파일 확인: `shasum models/K1_fast_standup.onnx`의 앞 16자가 `1fb0c7e6e8f09856`이다.
