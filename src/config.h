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
  // config: same broker, and the gemnav/* topic its consumers subscribe to.
  // rover_vio owns this topic; rover_bridge consumes it as either the active
  // pose source (pose_source: vio) or the ground-truth reference.
  std::string broker = "darkhorse";
  int port = 1883;
  std::string pose_topic = "gemnav/odometry_vio";
  std::string frame_id = "odom";
  std::string client_id = "rover_vio";

  // RealSense D435i capture. VIO uses the LEFT INFRARED stream: it is global
  // shutter (the color sensor is rolling shutter — bad for VIO), and the IR
  // emitter is disabled so the projected dot pattern doesn't pollute features.
  int ir_index = 1;        // 1 = left IR (cam0), 2 = right IR
  int width = 640;
  int height = 480;
  int fps = 30;
  std::string serial = "";  // optional: pin a specific device by serial

  // Gyro scale. 1.0 = raw (default — diagnose, don't band-aid). The live D435i
  // feed was seen reading ~2x while recordings read 1x with the same code; root
  // cause under investigation. Use --gyro-scale only for controlled tests.
  double gyro_scale = 1.0;

  // --imu-dump PATH: write the exact IMU the LIVE pipeline feeds OpenVINS, in
  // record_calib's CSV format (ns,wx,wy,wz,ax,ay,az). For diagnosing the live-
  // vs-recording gyro-scale discrepancy: do a known rotation and integrate this.
  std::string imu_dump_path = "";

  // IMU stream rates (Hz). 0 = let the SDK pick (D435i defaults gyro 200,
  // accel 63). The gyro supports 400 Hz — try --gyro-fps 400 to test whether
  // the 2x over-rotation is a 200 Hz-specific scaling quirk (then no scale hack).
  int gyro_fps = 0;
  int accel_fps = 0;

  // Impact-spike limiter (OPT-IN, default OFF). A collision injects a huge IMU
  // spike that VIO double-integrates into a position run-away; clamping |accel|
  // /|gyro| magnitude caps it without low-passing normal motion. Only active
  // while VIO is tracking (off during init, else it eats the static-init accel
  // jerk). Default off because a hand-held test jerk also exceeds the bound and
  // breaks tracking — enable for DRIVING tests, not hand-shaking. Suggested
  // when enabled: accel ~30 (3g), gyro ~8 (460 deg/s). 0 disables each.
  double accel_clamp = 0.0;   // m/s^2; 0 = off
  double gyro_clamp = 0.0;    // rad/s; 0 = off

  // Stream BOTH IR cameras and feed stereo to OpenVINS. Per-frame metric depth
  // from the baseline keeps pure in-place rotation from diverging (mono can't
  // observe depth without parallax). Default ON now that the stereo cam1 block
  // is calibrated in kalibr_imucam_chain.yaml and the estimator YAML is set
  // (use_stereo: true, max_cameras: 2). --mono falls back to single-camera.
  bool stereo = true;

  // Publish only every Nth VIO update (1 = every camera frame). VIO runs at
  // camera rate (~30 Hz); rover_bridge is happy with that.
  int publish_decimation = 1;

  // Publish in a ROVER BODY frame (REP-103: x-forward, y-left, z-up) with the
  // initial heading zeroed — instead of OpenVINS's native optical/global frame
  // (z-forward, y-down, arbitrary init yaw). --raw-yaw disables it (native frame).
  bool align_initial_yaw = true;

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
