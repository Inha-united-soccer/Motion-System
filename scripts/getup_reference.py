#!/usr/bin/env python3
"""일어나기 정책(motion/getup.cpp)의 기준 자료를 만든다.

C++ 코드와 따로, B-Human GetUpEngine.cpp의 fast 방식을 numpy로 적은 것이다. 여기서 나온 숫자와 C++의 숫자가
같은지를 tests/test_getup.cpp가 본다. 정책 파일을 바꾸면 다시 돌려 tests/data/getup_reference.txt를 새로 만든다.

  사용: python3 scripts/getup_reference.py        (motion_system 폴더에서. numpy와 onnx가 있어야 한다)

파일의 줄:
  start                                 새 시도 (앞 출력 0)
  step  q22 dq22 roll pitch gyro3 입력72 출력22(자르기 전) 목표22
  cmd   측정각22 보낼각도22              바로 앞 step의 목표로 계산한 것
  fixed 출력22                           입력 x[i] = 0.01 * ((i mod 7) - 3) 의 출력. motion_check getup과 비교한다
"""
import re
import sys
from pathlib import Path

import numpy as np
import onnx
from onnx import numpy_helper

ROOT = Path(__file__).resolve().parent.parent
MODEL = ROOT / "models" / "K1_fast_standup.onnx"
OUT = ROOT / "tests" / "data" / "getup_reference.txt"


def rep(head, arm, leg):
    """머리 2, 팔 4(왼쪽과 오른쪽이 같다), 다리 6(왼쪽과 오른쪽이 같다) → 관절 22개"""
    return np.array(list(head) + list(arm) * 2 + list(leg) * 2, dtype=np.float64)


# GetUpEngine.cpp의 offsetFast. 순서는 로봇 관절 순서이다.
OFFSET = np.array([0, 0, 0, -1.4, -0.4, 0, 0, 1.4, 0.4, 0, -0.2, 0, 0, 0.4, -0.2, 0, -0.2, 0, 0, 0.4, -0.2, 0], dtype=np.float64)
# Additional Policies/motorParameters_k1.cfg의 low
KP = rep([10, 10], [20] * 4, [40, 40, 40, 40, 30, 30])
MAX_TORQUE = rep([7, 7], [14] * 4, [40, 40, 36, 56, 36, 36])
ACTION_CLIP = 3.0


def joint_limits():
    """robot/joints.cpp의 표에서 관절 범위를 읽는다."""
    rows = re.findall(r'\{"(\w+)",\s*(-?[\d.]+)f,\s*(-?[\d.]+)f,', (ROOT / "robot" / "joints.cpp").read_text())
    assert len(rows) == 22, len(rows)
    return np.array([float(r[1]) for r in rows]), np.array([float(r[2]) for r in rows])


class Net:
    """ONNX 파일의 가중치만 읽어 Gemm → Elu를 numpy로 계산한다."""

    def __init__(self, path):
        graph = onnx.load(str(path)).graph
        weights = {i.name: numpy_helper.to_array(i).astype(np.float32) for i in graph.initializer}
        self.layers = []
        for node in graph.node:
            if node.op_type == "Gemm":
                self.layers.append((weights[node.input[1]], weights[node.input[2]]))
            else:
                assert node.op_type == "Elu", node.op_type
        assert self.layers[0][0].shape[1] == 72 and self.layers[-1][0].shape[0] == 22

    def __call__(self, x):
        y = np.asarray(x, dtype=np.float32)
        for k, (w, b) in enumerate(self.layers):
            y = w @ y + b
            if k < len(self.layers) - 1:
                y = np.where(y > 0, y, np.exp(np.minimum(y, 0)) - 1)
        return y.astype(np.float64)


def main():
    net = Net(MODEL)
    lo, hi = joint_limits()
    rng = np.random.default_rng(0)
    fmt = lambda values: " ".join("%.8g" % v for v in values)
    lines = []
    for _ in range(3):
        lines.append("start")
        last = np.zeros(22)
        for _ in range(5):
            q = rng.uniform(lo - 0.2, hi + 0.2)
            dq = rng.normal(0, 2, 22)
            roll, pitch = rng.uniform(-np.pi, np.pi), rng.uniform(-np.pi / 2, np.pi / 2)
            gyro = rng.normal(0, 1, 3)
            qc = np.clip(q, lo, hi)
            gravity = [np.sin(pitch), -np.cos(pitch) * np.sin(roll), -np.cos(pitch) * np.cos(roll)]
            obs = np.concatenate([gyro, gravity, qc - OFFSET, dq * 0.1, last])
            raw = net(obs)
            last = np.clip(raw, -ACTION_CLIP, ACTION_CLIP)
            target = qc + last
            lines.append("step " + fmt(np.concatenate([q, dq, [roll, pitch], gyro, obs, raw, target])))
            for measured in (target + rng.normal(0, 0.05, 22), q + rng.normal(0, 0.3, 22)):
                limit = MAX_TORQUE / KP
                lines.append("cmd " + fmt(np.concatenate([measured, measured + np.clip(target - measured, -limit, limit)])))
    fixed = net(np.array([0.01 * ((i % 7) - 3) for i in range(72)]))
    lines.append("fixed " + fmt(fixed))
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text("\n".join(lines) + "\n")
    print("저장:", OUT.relative_to(ROOT), len(lines), "줄")
    print("motion_check getup이 내야 하는 출력 22개:")
    print(" ".join("%.6f" % v for v in fixed))


if __name__ == "__main__":
    sys.exit(main())
