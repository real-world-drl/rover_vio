// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Peter Bohm
#pragma once

#include <cstdint>
#include <string>

namespace rover_vio {

// Runtime options for the node itself (the OpenVINS estimator has its own YAML
// config — see --ov-config / config/d435i/estimator_config.yaml). Populated
// from CLI flags in main.cpp.
struct Options {
  // OpenVINS estimator config (intrinsics/extrinsics/IMU noise live there).
  std::string ov_config = "config/d435i/estimator_config.yaml";

  // MQTT output (the shared pose contract; localhost broker by default).
  std::string broker = "localhost";
  int port = 1883;
  std::string pose_topic = "rover/vio/pose";
  std::string frame_id = "odom";
  std::string client_id = "rover_vio";

  // RealSense D435i capture. VIO uses the LEFT INFRARED stream: it is global
  // shutter (the color sensor is rolling shutter — bad for VIO), and the IR
  // emitter is disabled so the projected dot pattern doesn't pollute features.
  int ir_index = 1;        // 1 = left IR, 2 = right IR
  int width = 640;
  int height = 480;
  int fps = 30;
  std::string serial = "";  // optional: pin a specific device by serial

  // Publish only every Nth VIO update (1 = every camera frame). VIO runs at
  // camera rate (~30 Hz); rover_bridge is happy with that.
  int publish_decimation = 1;
};

}  // namespace rover_vio
