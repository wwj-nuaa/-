cmake_minimum_required(VERSION 3.16)
project(infantry_auto_aim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(INFANTRY_AIM_BUILD_TESTS "Build module test programs" ON)
option(INFANTRY_AIM_ENABLE_HIK "Build Hikrobot MVS camera backend" ON)

find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs highgui videoio)
find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)

if(INFANTRY_AIM_ENABLE_HIK)
  set(MVS_ROOT "/opt/MVS" CACHE PATH "Hikrobot MVS installation path")
  find_path(MVS_INCLUDE_DIR MvCameraControl.h HINTS "${MVS_ROOT}/include")
  if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64|AMD64)$")
    set(MVS_ARCH 64)
  elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
    set(MVS_ARCH aarch64)
  endif()
  find_library(MVS_LIBRARY MvCameraControl HINTS "${MVS_ROOT}/lib/${MVS_ARCH}")
  if(MVS_INCLUDE_DIR AND MVS_LIBRARY)
    set(INFANTRY_AIM_HAS_MVS TRUE)
    message(STATUS "Hikrobot MVS backend enabled")
  else()
    message(WARNING "MVS SDK missing. The project builds, but hik_camera_test and infantry_auto_aim cannot acquire images.")
  endif()
endif()

add_library(aim_core STATIC
  src/config.cpp
  src/armor_trajectory_predictor.cpp
  src/protocol.cpp
  src/serial_port.cpp
  src/gimbal_controller.cpp
)
target_include_directories(aim_core PUBLIC include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(aim_core PUBLIC yaml-cpp Threads::Threads ${OpenCV_LIBS})
target_compile_options(aim_core PRIVATE -Wall -Wextra -Wpedantic)

# The detector is intentionally a separate library.  Replacing it only requires
# another implementation of infantry_aim::ArmorDetector.
add_library(armor_detector STATIC src/traditional_armor_detector.cpp)
target_include_directories(armor_detector PUBLIC include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(armor_detector PUBLIC aim_core ${OpenCV_LIBS})
target_compile_options(armor_detector PRIVATE -Wall -Wextra -Wpedantic)

add_library(camera_io STATIC src/hik_camera.cpp)
target_include_directories(camera_io PUBLIC include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(camera_io PUBLIC aim_core ${OpenCV_LIBS})
if(INFANTRY_AIM_HAS_MVS)
  target_compile_definitions(camera_io PRIVATE INFANTRY_AIM_HAS_MVS=1)
  target_include_directories(camera_io PRIVATE "${MVS_INCLUDE_DIR}")
  target_link_libraries(camera_io PUBLIC "${MVS_LIBRARY}")
endif()

add_library(debug_visualization STATIC src/debug_overlay.cpp)
target_include_directories(debug_visualization PUBLIC include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(debug_visualization PUBLIC aim_core ${OpenCV_LIBS})
target_compile_options(debug_visualization PRIVATE -Wall -Wextra -Wpedantic)

add_executable(infantry_auto_aim src/main.cpp)
target_link_libraries(infantry_auto_aim PRIVATE aim_core armor_detector camera_io)

if(INFANTRY_AIM_HAS_MVS)
  add_subdirectory(diagnostics)
endif()

if(INFANTRY_AIM_BUILD_TESTS)
  enable_testing()
  function(add_aim_test target)
    add_executable(${target} tests/${target}.cpp)
    target_link_libraries(${target} PRIVATE ${ARGN})
    add_test(NAME ${target} COMMAND ${target})
  endfunction()
  add_aim_test(protocol_test aim_core)
  add_aim_test(gimbal_controller_test aim_core)
  add_aim_test(config_test aim_core)
  add_aim_test(armor_detector_test armor_detector)
  add_aim_test(armor_trajectory_predictor_test aim_core)
  add_aim_test(debug_overlay_test debug_visualization)
  add_aim_test(uart_parser_test aim_core)
  set_tests_properties(config_test PROPERTIES WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")
  add_executable(hik_camera_test tests/hik_camera_test.cpp)
  target_link_libraries(hik_camera_test PRIVATE camera_io)

  function(add_visual_test target)
    add_executable(${target} tests/${target}.cpp)
    target_link_libraries(${target} PRIVATE ${ARGN} debug_visualization)
  endfunction()
  add_visual_test(camera_capture_display_test camera_io)
  add_visual_test(camera_live_display_test camera_io)
  add_visual_test(camera_detector_test camera_io armor_detector)
  add_visual_test(camera_predictor_test camera_io armor_detector)
  add_visual_test(offline_image_detector_test armor_detector)
  add_visual_test(offline_video_predictor_test armor_detector)
endif()

