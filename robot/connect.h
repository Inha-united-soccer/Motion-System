#pragma once
#include <string>

// 로봇과의 통신을 연다. 프로그램에서 한 번, robot/의 다른 것을 만들기 전에 부른다.
void connectRobot(const std::string& network);
