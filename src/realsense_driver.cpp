// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Peter Bohm

#include "realsense_driver.h"

#include <librealsense2/rs.hpp>

#include <iostream>

namespace rover_vio {

RealSenseDriver::RealSenseDriver(const Options &opts) : opts_(opts) {}

RealSenseDriver::~RealSenseDriver() { stop(); }

void RealSenseDriver::start() {
  rs2::config cfg;
  if (!opts_.serial.empty()) cfg.enable_device(opts_.serial);

  // Left IR (Y8, global shutter). The motion module streams are added at native
  // rates (let the SDK pick; D435i is ~200 Hz gyro / ~250 Hz accel).
  cfg.enable_stream(RS2_STREAM_INFRARED, opts_.ir_index, opts_.width, opts_.height,
                    RS2_FORMAT_Y8, opts_.fps);
  cfg.enable_stream(RS2_STREAM_ACCEL, RS2_FORMAT_MOTION_XYZ32F);
  cfg.enable_stream(RS2_STREAM_GYRO, RS2_FORMAT_MOTION_XYZ32F);

  pipe_ = std::make_unique<rs2::pipeline>();
  auto profile = pipe_->start(cfg, [this](const rs2::frame &f) { on_frame(&f); });

  // Post-start device tweaks. The depth/stereo module owns both the IR emitter
  // and the IR sensors.
  auto dev = profile.get_device();
  for (auto &sensor : dev.query_sensors()) {
    if (sensor.supports(RS2_OPTION_EMITTER_ENABLED))
      sensor.set_option(RS2_OPTION_EMITTER_ENABLED, opts_.emitter ? 1.f : 0.f);
    // Global time ON: the D435i's IR/depth and motion modules have separate
    // hardware clocks. With global time off, their raw timestamps live in
    // different domains and aren't comparable, so VIO can't find IMU samples
    // bracketing each image ("not enough readings") and fusion is inconsistent.
    // Global time reconciles every sensor onto one common host-clock base.
    if (sensor.supports(RS2_OPTION_GLOBAL_TIME_ENABLED))
      sensor.set_option(RS2_OPTION_GLOBAL_TIME_ENABLED, 1.f);
  }

  std::cout << "[rs] D435i started: IR" << opts_.ir_index << " " << opts_.width
            << "x" << opts_.height << "@" << opts_.fps
            << ", accel+gyro, emitter " << (opts_.emitter ? "ON" : "off")
            << ", global-time on" << std::endl;
}

void RealSenseDriver::stop() {
  if (pipe_) {
    try {
      pipe_->stop();
    } catch (...) {
    }
    pipe_.reset();
  }
}

void RealSenseDriver::on_frame(const void *frame) {
  const rs2::frame &f = *static_cast<const rs2::frame *>(frame);

  // A synchronized video stream is delivered as a frameset (composite frame);
  // motion samples arrive as individual frames. Unwrap framesets so the IR
  // frame inside actually gets handled — otherwise it silently falls through.
  if (auto fs = f.as<rs2::frameset>()) {
    for (const rs2::frame &sub : fs) handle_frame(sub);
    return;
  }
  handle_frame(f);
}

void RealSenseDriver::handle_frame(const rs2::frame &f) {
  if (auto mf = f.as<rs2::motion_frame>()) {
    const auto stream = mf.get_profile().stream_type();
    const rs2_vector v = mf.get_motion_data();
    const double t = mf.get_timestamp() * 1e-3;  // ms -> s

    if (stream == RS2_STREAM_ACCEL) {
      last_accel_ = Eigen::Vector3d(v.x, v.y, v.z);
      have_accel_ = true;
    } else if (stream == RS2_STREAM_GYRO) {
      if (!have_accel_ || !imu_cb_) return;
      // NOTE: this holds the most recent accel and pairs it with each gyro
      // sample. Accel (~250 Hz) is faster than gyro (~200 Hz) on the D435i so
      // the hold is short, but linear interpolation of accel to the gyro time
      // is more correct — upgrade here if VIO quality demands it.
      imu_cb_(t, Eigen::Vector3d(v.x, v.y, v.z), last_accel_);
    }
    return;
  }

  if (auto vf = f.as<rs2::video_frame>()) {
    if (vf.get_profile().stream_type() != RS2_STREAM_INFRARED) return;
    if (!image_cb_) return;
    const double t = vf.get_timestamp() * 1e-3;  // ms -> s
    cv::Mat img(cv::Size(vf.get_width(), vf.get_height()), CV_8UC1,
                const_cast<void *>(vf.get_data()), cv::Mat::AUTO_STEP);
    // clone(): the frame's buffer is recycled after the callback returns.
    image_cb_(t, img.clone());
  }
}

}  // namespace rover_vio
