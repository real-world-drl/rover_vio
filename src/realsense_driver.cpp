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

  left_index_ = opts_.ir_index;                 // cam0 (default 1 = left)
  right_index_ = (opts_.ir_index == 1) ? 2 : 1; // cam1 = the other IR

  // Left IR (Y8, global shutter). The motion module streams are added at native
  // rates (let the SDK pick; D435i is ~200 Hz gyro / ~250 Hz accel).
  cfg.enable_stream(RS2_STREAM_INFRARED, left_index_, opts_.width, opts_.height,
                    RS2_FORMAT_Y8, opts_.fps);
  // Right IR for stereo VIO: per-frame metric depth from the baseline, so pure
  // in-place rotation (no temporal parallax) is no longer degenerate. Emitter
  // stays off — stereo matches the passive scene, not the projected dots.
  if (opts_.stereo)
    cfg.enable_stream(RS2_STREAM_INFRARED, right_index_, opts_.width, opts_.height,
                      RS2_FORMAT_Y8, opts_.fps);
  if (opts_.accel_fps > 0)
    cfg.enable_stream(RS2_STREAM_ACCEL, RS2_FORMAT_MOTION_XYZ32F, opts_.accel_fps);
  else
    cfg.enable_stream(RS2_STREAM_ACCEL, RS2_FORMAT_MOTION_XYZ32F);
  if (opts_.gyro_fps > 0)
    cfg.enable_stream(RS2_STREAM_GYRO, RS2_FORMAT_MOTION_XYZ32F, opts_.gyro_fps);
  else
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

  // Report the ACTUAL negotiated gyro/accel stream rates — a 2x gyro-rate vs.
  // timestamp mismatch is the prime suspect for the observed 2x over-rotation.
  int gyro_fps = 0, accel_fps = 0;
  for (const auto &sp : profile.get_streams()) {
    if (sp.stream_type() == RS2_STREAM_GYRO) gyro_fps = sp.fps();
    else if (sp.stream_type() == RS2_STREAM_ACCEL) accel_fps = sp.fps();
  }

  std::cout << "[rs] D435i started: "
            << (opts_.stereo ? "stereo IR" : "mono IR")
            << " (left=" << left_index_;
  if (opts_.stereo) std::cout << " right=" << right_index_;
  std::cout << ") " << opts_.width << "x" << opts_.height << "@" << opts_.fps
            << ", gyro@" << gyro_fps << "Hz accel@" << accel_fps << "Hz"
            << ", gyro_scale=" << opts_.gyro_scale
            << ", spike-clamp accel=" << opts_.accel_clamp
            << " gyro=" << opts_.gyro_clamp
            << ", emitter " << (opts_.emitter ? "ON" : "off")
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

  // Synchronized video streams arrive as a frameset (the IR pair is in one);
  // motion samples arrive as individual frames. Pull both IR frames out of the
  // frameset so they're emitted as one synchronized pair; pass any motion
  // sub-frames through to the IMU handler.
  if (auto fs = f.as<rs2::frameset>()) {
    cv::Mat left, right;
    double t = 0.0;
    for (const rs2::frame &sub : fs) {
      if (sub.as<rs2::motion_frame>()) { handle_frame(sub); continue; }
      auto vf = sub.as<rs2::video_frame>();
      if (!vf || vf.get_profile().stream_type() != RS2_STREAM_INFRARED) continue;
      const int idx = vf.get_profile().stream_index();
      // clone(): the frame buffer is recycled once the callback returns.
      cv::Mat img(cv::Size(vf.get_width(), vf.get_height()), CV_8UC1,
                  const_cast<void *>(vf.get_data()), cv::Mat::AUTO_STEP);
      t = vf.get_timestamp() * 1e-3;  // ms -> s (both IR share this stamp)
      if (idx == left_index_) left = img.clone();
      else if (idx == right_index_) right = img.clone();
    }
    if (!left.empty() && image_cb_) image_cb_(t, left, right);  // right empty = mono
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
      // Clamp impact spikes (collision shock) to a plausible magnitude so VIO
      // doesn't double-integrate them into a position run-away. See config.h.
      last_accel_ = clamp_spike(Eigen::Vector3d(v.x, v.y, v.z), opts_.accel_clamp);
      have_accel_ = true;
    } else if (stream == RS2_STREAM_GYRO) {
      if (!have_accel_ || !imu_cb_) return;
      // NOTE: this holds the most recent accel and pairs it with each gyro
      // sample. Accel (~250 Hz) is faster than gyro (~200 Hz) on the D435i so
      // the hold is short, but linear interpolation of accel to the gyro time
      // is more correct — upgrade here if VIO quality demands it.
      // gyro_scale: workaround knob for the observed ~2x over-rotation (set 0.5
      // to test). Only a stopgap — if the root cause is timestamp/dt, fix that.
      const double g = opts_.gyro_scale;
      const Eigen::Vector3d w =
          clamp_spike(Eigen::Vector3d(v.x * g, v.y * g, v.z * g), opts_.gyro_clamp);
      imu_cb_(t, w, last_accel_);
    }
    return;
  }

  // Fallback for an IR frame delivered individually (not in a frameset) — emit
  // as mono (left only). The normal path pairs both IR in on_frame's frameset
  // branch above.
  if (auto vf = f.as<rs2::video_frame>()) {
    if (vf.get_profile().stream_type() != RS2_STREAM_INFRARED) return;
    if (vf.get_profile().stream_index() != left_index_ || !image_cb_) return;
    const double t = vf.get_timestamp() * 1e-3;  // ms -> s
    cv::Mat img(cv::Size(vf.get_width(), vf.get_height()), CV_8UC1,
                const_cast<void *>(vf.get_data()), cv::Mat::AUTO_STEP);
    // clone(): the frame's buffer is recycled after the callback returns.
    image_cb_(t, img.clone(), cv::Mat());
  }
}

Eigen::Vector3d RealSenseDriver::clamp_spike(const Eigen::Vector3d &v,
                                             double max_mag) {
  // Off until VIO is tracking — the static initializer needs the raw accel jerk
  // to trigger ("no accel jerk detected" if we suppress it during init).
  if (max_mag <= 0.0 || !clamp_active_.load()) return v;
  const double n = v.norm();
  if (n > max_mag) {
    ++imu_clamped_;
    return v * (max_mag / n);
  }
  return v;
}

}  // namespace rover_vio
