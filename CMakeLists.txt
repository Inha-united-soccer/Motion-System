cmake_minimum_required(VERSION 3.16)
project(motion_system LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)
include_directories(${PROJECT_SOURCE_DIR})

# rules: 규칙과 자료. Booster SDK 없이 빌드하고, Mac에서도 시험한다.
add_library(rules STATIC
  common/config.cpp common/log.cpp
  guard/guard_logic.cpp guard/command_watch.cpp
  motion/motion_state.cpp motion/hold_detector.cpp motion/limp.cpp
  motion/pose_file.cpp motion/prepare.cpp motion/commander.cpp
  motion/command_source.cpp motion/policy.cpp motion/fall.cpp
  robot/joints.cpp robot/ball_message.cpp)

enable_testing()
file(GLOB TEST_SOURCES CONFIGURE_DEPENDS tests/test_*.cpp)
foreach(source ${TEST_SOURCES})
  get_filename_component(name ${source} NAME_WE)
  add_executable(${name} ${source})
  target_link_libraries(${name} rules)
  add_test(NAME ${name} COMMAND ${name} WORKING_DIRECTORY ${PROJECT_SOURCE_DIR})  # config/를 읽는 시험이 있다
endforeach()
find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
  add_test(NAME test_patch_button_topic
           COMMAND ${Python3_EXECUTABLE} -B ${PROJECT_SOURCE_DIR}/tests/test_patch_button_topic.py)
endif()

# 여기부터는 로봇에서만 빌드한다.
find_path(BOOSTER_INCLUDE booster/robot/b1/b1_loco_client.hpp)
find_library(BOOSTER_LIBRARY booster_robotics_sdk)
if(BOOSTER_INCLUDE AND BOOSTER_LIBRARY)
  find_package(Threads REQUIRED)

  # robot_io: 로봇 입출력. Booster SDK는 이 안에서만 쓴다.
  add_library(robot_io STATIC
    robot/connect.cpp robot/mode.cpp robot/buttons.cpp robot/joint_io.cpp robot/led.cpp robot/sound.cpp
    robot/joystick.cpp robot/topics.cpp)
  target_include_directories(robot_io SYSTEM PRIVATE ${BOOSTER_INCLUDE})
  target_link_libraries(robot_io PUBLIC rules ${BOOSTER_LIBRARY} Threads::Threads ${CMAKE_DL_LIBS} rt)

  # 프로그램 세 개. 시작 파일은 apps/에 있다.
  add_executable(motion_guard apps/guard_main.cpp guard/guard.cpp guard/runner_process.cpp common/cpu.cpp)
  add_executable(motion_runner apps/runner_main.cpp motion/runner.cpp motion/indicator.cpp common/cpu.cpp)
  add_executable(motion_check apps/check_main.cpp common/cpu.cpp)
  foreach(program guard runner check)
    target_link_libraries(motion_${program} robot_io)
  endforeach()
else()
  message(STATUS "Booster SDK가 없어 규칙과 시험만 빌드합니다.")
endif()
