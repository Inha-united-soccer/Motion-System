cmake_minimum_required(VERSION 3.16)
project(motion_system LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)
include_directories(${PROJECT_SOURCE_DIR})

# rules: 규칙과 자료. Booster SDK와 ONNX Runtime 없이 빌드하고, Mac에서도 시험한다.
add_library(rules STATIC
  common/config.cpp common/log.cpp
  guard/guard_logic.cpp guard/command_watch.cpp
  motion/motion_state.cpp motion/hold_detector.cpp motion/limp.cpp
  motion/pose_file.cpp motion/prepare.cpp motion/commander.cpp
  motion/command_source.cpp motion/policy.cpp motion/fall.cpp motion/getup.cpp
  robot/joints.cpp robot/ball_message.cpp robot/goal_message.cpp)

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

option(INHA_ROS_SIM "ROS 2 가상 K1 전용 motion_runner 빌드" OFF)
if(NOT INHA_ROS_SIM)
  find_path(BOOSTER_INCLUDE booster/robot/b1/b1_loco_client.hpp)
  find_library(BOOSTER_LIBRARY booster_robotics_sdk)
endif()
if(INHA_ROS_SIM OR (BOOSTER_INCLUDE AND BOOSTER_LIBRARY))
  find_package(Threads REQUIRED)

  # ONNX Runtime: 정책 파일(models/*.onnx)을 읽는 라이브러리. 헤더는 third_party/onnxruntime/include에 있고,
  # 라이브러리 파일은 로봇에 있는 것을 쓴다. 아래 순서로 찾는다. -DONNXRUNTIME_LIBRARY=<파일>로 직접 정할 수도 있다.
  set(ONNXRUNTIME_INCLUDE ${PROJECT_SOURCE_DIR}/third_party/onnxruntime/include CACHE PATH "ONNX Runtime 헤더 폴더")
  set(ONNXRUNTIME_LIBRARY "" CACHE FILEPATH "libonnxruntime 파일")
  if(NOT ONNXRUNTIME_LIBRARY)
    foreach(pattern
            ${PROJECT_SOURCE_DIR}/third_party/onnxruntime/lib/libonnxruntime.so*
            /opt/booster/lib/motion/libonnxruntime.so
            $ENV{HOME}/.local/lib/python3*/site-packages/onnxruntime/capi/libonnxruntime.so*)
      file(GLOB found ${pattern})
      if(found)
        list(GET found 0 first)
        set(ONNXRUNTIME_LIBRARY ${first} CACHE FILEPATH "libonnxruntime 파일" FORCE)
        break()
      endif()
    endforeach()
  endif()
  if(NOT ONNXRUNTIME_LIBRARY)
    message(FATAL_ERROR "ONNX Runtime 라이브러리(libonnxruntime.so)를 찾지 못했습니다. "
                        "third_party/onnxruntime/README.md의 세 곳 가운데 하나에 있어야 합니다.")
  endif()
  if(NOT EXISTS ${ONNXRUNTIME_LIBRARY})
    message(FATAL_ERROR "ONNX Runtime 라이브러리가 그 자리에 없습니다: ${ONNXRUNTIME_LIBRARY}. build 폴더를 지우고 다시 빌드하세요.")
  endif()
  message(STATUS "ONNX Runtime 라이브러리: ${ONNXRUNTIME_LIBRARY}")

  # 찾은 파일을 build/onnxruntime/에 연결해 두고 그 폴더만 실행 경로에 넣는다.
  # 원래 폴더를 넣으면 그 안의 다른 라이브러리까지 우리 프로그램이 먼저 집어 갈 수 있다.
  execute_process(COMMAND readelf -d ${ONNXRUNTIME_LIBRARY} OUTPUT_VARIABLE onnx_dynamic ERROR_QUIET)
  string(REGEX MATCH "soname: \\[([^]]+)\\]" onnx_match "${onnx_dynamic}")
  set(onnx_name ${CMAKE_MATCH_1})
  if(NOT onnx_name)
    get_filename_component(onnx_name ${ONNXRUNTIME_LIBRARY} NAME)
  endif()
  get_filename_component(onnx_real ${ONNXRUNTIME_LIBRARY} REALPATH)
  file(MAKE_DIRECTORY ${CMAKE_BINARY_DIR}/onnxruntime)
  file(CREATE_LINK ${onnx_real} ${CMAKE_BINARY_DIR}/onnxruntime/${onnx_name} SYMBOLIC)
  set(ONNXRUNTIME_LINK ${CMAKE_BINARY_DIR}/onnxruntime/${onnx_name})

  if(INHA_ROS_SIM)
    add_subdirectory(ros)
    return()
  endif()

  # robot_io: 로봇 입출력과 정책 파일 읽기. Booster SDK와 ONNX Runtime은 이 안에서만 쓴다.
  add_library(robot_io STATIC
    robot/connect.cpp robot/mode.cpp robot/buttons.cpp robot/joint_io.cpp robot/led.cpp robot/sound.cpp
    robot/joystick.cpp robot/topics.cpp robot/onnx_model.cpp)
  target_include_directories(robot_io SYSTEM PRIVATE ${BOOSTER_INCLUDE} ${ONNXRUNTIME_INCLUDE})
  target_link_libraries(robot_io PUBLIC rules ${BOOSTER_LIBRARY} ${ONNXRUNTIME_LINK} Threads::Threads ${CMAKE_DL_LIBS} rt)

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
