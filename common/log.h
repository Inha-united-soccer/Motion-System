#pragma once

double now();  // 초. 거꾸로 가지 않는 시계

// 시각을 붙여 한 줄 출력한다.
void logLine(const char* format, ...) __attribute__((format(printf, 1, 2)));
