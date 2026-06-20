// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Peter Bohm
#pragma once

#include <string>

namespace rover_vio {

struct Options;

// Query the connected D435i and print its factory IR intrinsics + IMU->IR
// extrinsic, formatted for config/d435i/kalibr_imucam_chain.yaml. Used by the
// --print-calib mode; does not run VIO or touch MQTT.
void print_calibration(const Options &o);

// Grab one IR frame (with the configured emitter setting), save it to `path`,
// and print its mean brightness. Used by --save-frame to check whether the
// tracker is being fed a usable (bright, textured) image.
void save_ir_frame(const Options &o, const std::string &path);

// Record a synchronized IR + IMU dataset for `seconds` into `dir`, in Kalibr's
// expected layout (dir/cam0/<timestamp_ns>.png + dir/imu0.csv). Used by
// --record-calib to capture a cam-IMU calibration dataset on the rover.
void record_calib(const Options &o, const std::string &dir, double seconds);

}  // namespace rover_vio
