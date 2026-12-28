#!/usr/bin/env python3
"""정책 파일에 정해진 입력을 넣었을 때의 출력을 찍는다.

`./build/motion_check policy`와 같은 입력(i번째 값이 sin(0.37 * i))을 넣으므로 두 출력이 같아야 한다.
ONNX로 변환한 파일이 원래 정책과 같은지 한 번 확인하는 도구이고, 로봇에서 도는 프로그램에는 들어가지 않는다.

    python3 scripts/policy_reference.py 원래정책.pt        # torch로 돌린다 (TorchScript)
    python3 scripts/policy_reference.py models/walk_kick.onnx   # Python의 onnxruntime으로 돌린다
"""
import math
import sys

INPUTS = 516


def main() -> int:
    if len(sys.argv) != 2:
        print(__doc__)
        return 1
    path = sys.argv[1]
    values = [math.sin(0.37 * i) for i in range(INPUTS)]
    if path.endswith(".onnx"):
        import numpy as np
        import onnxruntime

        session = onnxruntime.InferenceSession(path, providers=["CPUExecutionProvider"])
        name = session.get_inputs()[0].name
        output = session.run(None, {name: np.array([values], dtype=np.float32)})[0].reshape(-1).tolist()
    else:
        import torch

        model = torch.jit.load(path, map_location="cpu").eval()
        with torch.no_grad():
            output = model(torch.tensor([values], dtype=torch.float32)).reshape(-1).tolist()
    print(f"출력 {len(output)}개:" + "".join(f" {value:.6f}" for value in output))
    return 0


if __name__ == "__main__":
    sys.exit(main())
