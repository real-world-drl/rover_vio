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

  // MQTT output (the shared pose contract). Defaults match rover_bridge's
  // config: same broker, and the pose topic its consumers already subscribe to
  // (rover_vio publishes the VIO pose there in place of wheel odometry).
  std::string broker = "darkhorse";
  int port = 1883;
  std::string pose_topic = "r2/slam/odom/tip/pose";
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

  // --print-calib: dump factory intrinsics/extrinsics for the config and exit,
  // instead of running VIO.
  bool print_calib = false;

  // --save-frame PATH: grab one IR frame, write it (+ mean brightness) and exit.
  // Lets you see what the tracker sees — a dark/blank frame means no features.
  std::string save_frame_path = "";

  // --emitter: keep the IR projector ON. Normally off for VIO (the dot pattern
  // is camera-fixed), but a useful A/B test — if tracking only holds with it on,
  // the emitter-off scene is too feature-poor.
  bool emitter = false;

  // --record-calib DIR: record a synchronized IR+IMU dataset (Kalibr layout:
  // DIR/cam0/<ns>.png + DIR/imu0.csv) for cam-IMU calibration, then exit.
  std::string record_calib_dir = "";
  double record_seconds = 60.0;  // --record-seconds N
};

}  // namespace rover_vio
