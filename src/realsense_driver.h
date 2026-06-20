// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Peter Bohm
#pragma once

#include <Eigen/Core>
#include <functional>
#include <memory>
#include <opencv2/core.hpp>

#include "config.h"

namespace rs2 { class pipeline; }

namespace rover_vio {

// Drives the D435i for VIO: left INFRARED (global shutter, emitter OFF) + the
// motion module (accel + gyro). Delivers measurements via callbacks on the
// RealSense callback thread(s).
//
// Why these choices (see README "Why these stream settings"):
//   - IR not color: the color sensor is rolling shutter; IR is global shutter.
//   - Emitter OFF: the projected dot pattern is camera-fixed, not world-fixed,
//     and would be tracked as bogus features.
//   - Global-time OFF: use the device hardware clock so camera and IMU stamps
//     share a monotonic base (VIO is very sensitive to cam-IMU time offset;
//     the D435i co-timestamps them in firmware — the whole reason to prefer it
//     over an external IMU).
class RealSenseDriver {
public:
  // wm = gyro (rad/s), am = accel (m/s^2); both at timestamp t (seconds).
  using ImuCallback = std::function<void(double t, const Eigen::Vector3d &wm,
                                         const Eigen::Vector3d &am)>;
  // Single-channel 8-bit IR image at timestamp t (seconds).
  using ImageCallback = std::function<void(double t, const cv::Mat &image)>;

  explicit RealSenseDriver(const Options &opts);
  ~RealSenseDriver();

  void set_imu_callback(ImuCallback cb) { imu_cb_ = std::move(cb); }
  void set_image_callback(ImageCallback cb) { image_cb_ = std::move(cb); }

  void start();   // configures + starts the pipeline (throws on failure)
  void stop();

private:
  void on_frame(const void *frame);  // takes an rs2::frame (void* to keep header light)

  Options opts_;
  std::unique_ptr<rs2::pipeline> pipe_;
  ImuCallback imu_cb_;
  ImageCallback image_cb_;

  // Combine the separately-streamed accel + gyro into OpenVINS-style IMU
  // samples (latest accel held, emitted on each gyro). See cpp for the caveat.
  bool have_accel_ = false;
  Eigen::Vector3d last_accel_ = Eigen::Vector3d::Zero();
};

}  // namespace rover_vio
