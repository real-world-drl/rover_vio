// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Peter Bohm
#pragma once

#include <Eigen/Core>
#include <atomic>
#include <cstddef>
#include <functional>
#include <memory>
#include <opencv2/core.hpp>

#include "config.h"

namespace rs2 { class pipeline; class frame; }

namespace rover_vio {

// Drives the D435i for VIO: left INFRARED (global shutter, emitter OFF) + the
// motion module (accel + gyro). Delivers measurements via callbacks on the
// RealSense callback thread(s).
//
// Why these choices (see README "Why these stream settings"):
//   - IR not color: the color sensor is rolling shutter; IR is global shutter.
//   - Emitter OFF: the projected dot pattern is camera-fixed, not world-fixed,
//     and would be tracked as bogus features.
//   - Global-time ON: the D435i's IR/depth and motion modules run on separate
//     hardware clocks; global time maps every sensor onto one common host-clock
//     base so camera and IMU timestamps are comparable. With it off, the two
//     live in different domains and VIO can't pair images with IMU readings.
class RealSenseDriver {
public:
  // wm = gyro (rad/s), am = accel (m/s^2); both at timestamp t (seconds).
  using ImuCallback = std::function<void(double t, const Eigen::Vector3d &wm,
                                         const Eigen::Vector3d &am)>;
  // Synchronized IR pair at timestamp t (seconds): left always present, right
  // empty in mono mode (opts.stereo == false). Both come from one frameset, so
  // they share the timestamp (hardware-synced).
  using ImageCallback =
      std::function<void(double t, const cv::Mat &left, const cv::Mat &right)>;

  explicit RealSenseDriver(const Options &opts);
  ~RealSenseDriver();

  void set_imu_callback(ImuCallback cb) { imu_cb_ = std::move(cb); }
  void set_image_callback(ImageCallback cb) { image_cb_ = std::move(cb); }

  void start();   // configures + starts the pipeline (throws on failure)
  void stop();

  // Count of IMU samples whose accel/gyro magnitude was clamped (impact spikes).
  std::size_t imu_clamp_count() const { return imu_clamped_.load(); }

  // Enable spike clamping only while VIO is tracking. During (re)init the clamp
  // must be OFF: OpenVINS's static initializer triggers on a sharp accel jerk,
  // which the clamp would otherwise suppress ("no accel jerk detected"). main
  // sets this from vio.initialized() each frame.
  void set_clamp_active(bool v) { clamp_active_.store(v); }

private:
  void on_frame(const void *frame);       // top-level callback (unwraps framesets)
  void handle_frame(const rs2::frame &f);  // dispatch one motion/video frame
  // Saturate |v| to max_mag (preserving direction); counts when it fires.
  // max_mag <= 0 disables (returns v unchanged).
  Eigen::Vector3d clamp_spike(const Eigen::Vector3d &v, double max_mag);

  Options opts_;
  std::unique_ptr<rs2::pipeline> pipe_;
  ImuCallback imu_cb_;
  ImageCallback image_cb_;

  // IR stream indices: cam0 = left (opts.ir_index), cam1 = right (enabled only
  // when opts.stereo). The right stream is the other IR (1<->2).
  int left_index_ = 1;
  int right_index_ = 2;

  std::atomic<std::size_t> imu_clamped_{0};  // impact-spike clamp counter
  std::atomic<bool> clamp_active_{false};    // gated on VIO init (see set_clamp_active)

  // Combine the separately-streamed accel + gyro into OpenVINS-style IMU
  // samples (latest accel held, emitted on each gyro). See cpp for the caveat.
  bool have_accel_ = false;
  Eigen::Vector3d last_accel_ = Eigen::Vector3d::Zero();
};

}  // namespace rover_vio
