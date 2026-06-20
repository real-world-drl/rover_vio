# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.16)
project(rover_vio CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)  # VIO wants optimization
endif()

# --- Dependencies ----------------------------------------------------------
find_package(Threads REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(realsense2 REQUIRED)

# paho-mqtt-cpp. Modern installs export PahoMqttCpp::paho-mqttpp3; some distros
# only ship the C lib + headers, in which case set PAHO_MQTTPP_LIB / _INCLUDE
# by hand or install paho.mqtt.cpp from source.
find_package(PahoMqttCpp QUIET)

# --- OpenVINS --------------------------------------------------------------
# OpenVINS must be built WITHOUT ROS and installed. The cleanest path:
#
#   git clone https://github.com/rpng/open_vins
#   cd open_vins
#   # build + install ov_core, then ov_init, then ov_msckf into a prefix:
#   for pkg in ov_core ov_init ov_msckf; do
#     cmake -S $pkg -B build/$pkg -DCMAKE_BUILD_TYPE=Release \
#           -DCMAKE_INSTALL_PREFIX=$HOME/.local -DENABLE_ROS=OFF
#     cmake --build build/$pkg -j && cmake --install build/$pkg
#   done
#
# then configure rover_vio with -DCMAKE_PREFIX_PATH=$HOME/.local .
#
# find_package brings the exported targets (ov_msckf pulls ov_core/ov_init). If
# your OpenVINS version doesn't export CMake configs, see README "Building
# OpenVINS" for the add_subdirectory fallback.
find_package(ov_msckf REQUIRED)

# --- Target ----------------------------------------------------------------
add_executable(rover_vio
  src/main.cpp
  src/realsense_driver.cpp
  src/vio_estimator.cpp
  src/mqtt_pose_publisher.cpp
)

target_include_directories(rover_vio PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(rover_vio PRIVATE
  Threads::Threads
  Eigen3::Eigen
  ${OpenCV_LIBS}
  ${realsense2_LIBRARY}
  ov_msckf_lib            # transitively brings ov_init_lib / ov_core_lib
)

if(TARGET PahoMqttCpp::paho-mqttpp3)
  target_link_libraries(rover_vio PRIVATE PahoMqttCpp::paho-mqttpp3)
else()
  # Fallback for installs without the CMake config (link the C++ + C async libs).
  target_link_libraries(rover_vio PRIVATE paho-mqttpp3 paho-mqtt3a)
endif()
