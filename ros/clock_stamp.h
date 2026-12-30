#pragma once

#include <cstdint>
#include <optional>
#include <stdexcept>

// /clock의 첫 표본 전에는 ROS 시각이 0이다. 이미 시작한 시계가 0으로 돌아오면 역행이다.
inline std::optional<double> clockStamp(int64_t ns, int64_t& current) {
  if (ns < current) throw std::runtime_error("Simulation clock rewound");
  if (ns == 0) return std::nullopt;
  current = ns;
  return static_cast<double>(ns) * 1e-9;
}
