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
# OpenVINS's YamlParser (opencv_yaml_parse.h) uses boost::filesystem inline, so
# the symbols land in our object files and boost_filesystem must be on the link
# line (else: "DSO missing from command line" for libboost_filesystem).
find_package(Boost REQUIRED COMPONENTS filesystem system)

# paho-mqtt-cpp. Source installs export the PahoMqttCpp::paho-mqttpp3 target;
# Ubuntu's libpaho-mqttpp-dev may not ship the CMake config, in which case the
# fallback below links libpaho-mqttpp3 / libpaho-mqtt3a directly.
find_package(PahoMqttCpp QUIET)

# --- OpenVINS --------------------------------------------------------------
# OpenVINS does NOT export CMake config files (there is no ov_msckfConfig.cmake)
# and its standalone install often skips headers — so find_package() can't be
# used. We locate the built libraries and the headers directly. Point CMake at:
#
#   -DOPENVINS_INSTALL=<prefix>   the install prefix you used (libs; e.g. ~/.local)
#   -DOPENVINS_SRC=<path>         the cloned open_vins source tree (headers;
#                                 the package src/ dirs are the include roots)
#
# Either alone may suffice (install with headers, or build-tree libs + source
# headers); set both to be safe.
set(OPENVINS_INSTALL "$ENV{HOME}/.local" CACHE PATH "OpenVINS install prefix (libraries)")
# Defaults to the sibling checkout (workspace/robotics/open_vins); override if elsewhere.
set(OPENVINS_SRC "${CMAKE_CURRENT_SOURCE_DIR}/../open_vins" CACHE PATH "OpenVINS source tree (header include roots)")

find_library(OV_CORE_LIB  NAMES ov_core_lib  ov_core
             HINTS ${OPENVINS_INSTALL}/lib ${OPENVINS_SRC}/*/build /usr/local/lib)
find_library(OV_INIT_LIB  NAMES ov_init_lib  ov_init
             HINTS ${OPENVINS_INSTALL}/lib ${OPENVINS_SRC}/*/build /usr/local/lib)
find_library(OV_MSCKF_LIB NAMES ov_msckf_lib ov_msckf
             HINTS ${OPENVINS_INSTALL}/lib ${OPENVINS_SRC}/*/build /usr/local/lib)

# Header roots: ov_msckf headers are included as "core/..", "state/.."; ov_core
# as "utils/..", "types/..". The source src/ dirs are the canonical roots.
find_path(OV_MSCKF_INC core/VioManager.h
          HINTS ${OPENVINS_INSTALL}/include ${OPENVINS_INSTALL}/include/open_vins
                ${OPENVINS_SRC}/ov_msckf/src)
find_path(OV_CORE_INC utils/sensor_data.h
          HINTS ${OPENVINS_INSTALL}/include ${OPENVINS_INSTALL}/include/open_vins
                ${OPENVINS_SRC}/ov_core/src)
find_path(OV_INIT_INC init/InertialInitializer.h
          HINTS ${OPENVINS_INSTALL}/include ${OPENVINS_INSTALL}/include/open_vins
                ${OPENVINS_SRC}/ov_init/src)

if(NOT OV_MSCKF_LIB OR NOT OV_CORE_LIB OR NOT OV_MSCKF_INC OR NOT OV_CORE_INC)
  message(FATAL_ERROR
    "OpenVINS not located. Set -DOPENVINS_INSTALL=<prefix> and/or -DOPENVINS_SRC=<open_vins source>.\n"
    "  libs:    core=${OV_CORE_LIB}  init=${OV_INIT_LIB}  msckf=${OV_MSCKF_LIB}\n"
    "  headers: core=${OV_CORE_INC}  init=${OV_INIT_INC}  msckf=${OV_MSCKF_INC}")
endif()
message(STATUS "OpenVINS libs: ${OV_MSCKF_LIB};${OV_INIT_LIB};${OV_CORE_LIB}")

# --- Target ----------------------------------------------------------------
add_executable(rover_vio
  src/main.cpp
  src/realsense_driver.cpp
  src/vio_estimator.cpp
  src/mqtt_pose_publisher.cpp
  src/calib_print.cpp
)

target_include_directories(rover_vio PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${OpenCV_INCLUDE_DIRS}
  ${OV_MSCKF_INC} ${OV_CORE_INC} ${OV_INIT_INC}
)

target_link_libraries(rover_vio PRIVATE
  Threads::Threads
  Eigen3::Eigen
  ${OpenCV_LIBS}
  ${realsense2_LIBRARY}
  # msckf depends on init depends on core — link in that order. Built as shared
  # libs, their own deps (Ceres/etc.) resolve transitively.
  ${OV_MSCKF_LIB} ${OV_INIT_LIB} ${OV_CORE_LIB}
  Boost::filesystem Boost::system
)

if(TARGET PahoMqttCpp::paho-mqttpp3)
  target_link_libraries(rover_vio PRIVATE PahoMqttCpp::paho-mqttpp3)
else()
  # Fallback for installs without the CMake config (link the C++ + C async libs).
  target_link_libraries(rover_vio PRIVATE paho-mqttpp3 paho-mqtt3a)
endif()
